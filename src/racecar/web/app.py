from contextlib import asynccontextmanager
import json
import secrets
import re
from typing import Literal
from pathlib import Path

from fastapi import FastAPI,HTTPException,Request
from fastapi.responses import FileResponse,Response,StreamingResponse,JSONResponse
from pydantic import BaseModel,Field

from ..runtime import RuntimeService


class RunRequest(BaseModel):
    mode: Literal['simulation','replay','camera-preview','physical-race']='simulation'
    layout: Literal['oval','hairpin','serpentine']='oval'
    style: Literal['white','pink','dark']='white'
    seed: int=Field(default=1,ge=0,le=4294967295)
    source: str=''
    duration: float=Field(default=60,gt=0,le=600)
    max_throttle: float=Field(default=.4,ge=0,le=1)
    record: bool=True
    countdown: int=Field(default=3,ge=0,le=10)
    arm_ack: str=''


class RecordingRequest(BaseModel):
    enabled: bool


class LoginRequest(BaseModel):
    code: str=Field(max_length=128)


class FaultClearance(BaseModel):
    confirmed: bool=False


def create_app(root=None,*,access_code=None,**runtime_options):
    root=Path(root or Path(__file__).resolve().parents[3]).resolve()
    runtime=RuntimeService(root,**runtime_options)

    @asynccontextmanager
    async def lifespan(_):
        yield
        runtime.shutdown()

    app=FastAPI(title='Amazing Race',lifespan=lifespan)
    app.state.runtime=runtime
    session_token=secrets.token_urlsafe(32)

    @app.middleware('http')
    async def access_control(request:Request,call_next):
        if request.method in {'POST','PUT','DELETE','PATCH'}:
            origin=request.headers.get('origin')
            if origin and origin.rstrip('/')!=str(request.base_url).rstrip('/'):
                return JSONResponse({'detail':'Cross-origin control requests are forbidden'},status_code=403)
        authenticated=access_code is None or secrets.compare_digest(request.cookies.get('race_session','').encode(),session_token.encode())
        if not authenticated and request.url.path not in {'/','/api/login'}:
            return JSONResponse({'detail':'Enter the access code shown on the laptop'},status_code=401)
        request.state.authenticated=authenticated
        return await call_next(request)

    @app.get('/')
    def index(request:Request):
        return FileResponse(Path(__file__).with_name('index.html' if request.state.authenticated else 'login.html'))

    @app.post('/api/login')
    def login(request:LoginRequest):
        if access_code is None or not secrets.compare_digest(request.code.encode(),access_code.encode()):
            raise HTTPException(401,'Incorrect access code')
        response=JSONResponse({'authenticated':True})
        response.set_cookie('race_session',session_token,httponly=True,samesite='strict',max_age=3600)
        return response

    @app.get('/sync')
    def sync_screen(): return FileResponse(Path(__file__).with_name('sync.html'))

    @app.get('/static/dashboard.js')
    def javascript(): return FileResponse(Path(__file__).with_name('dashboard.js'),media_type='application/javascript')

    @app.get('/static/dashboard.css')
    def stylesheet(): return FileResponse(Path(__file__).with_name('dashboard.css'),media_type='text/css')

    @app.get('/api/status')
    def status(): return runtime.snapshot()

    @app.get('/api/sources')
    def sources():
        files=[]
        for folder in ('reference','recordings'):
            for path in (root/folder).rglob('*'):
                if path.is_file() and path.suffix.lower() in {'.mp4','.mkv','.nut','.avi'}:
                    files.append(str(path.relative_to(root)).replace('\\','/'))
        return files

    @app.post('/api/start')
    def start(request: RunRequest):
        try: return runtime.start(request.model_dump())
        except PermissionError as exc: raise HTTPException(403,str(exc)) from exc
        except (ValueError,RuntimeError) as exc: raise HTTPException(409,str(exc)) from exc

    @app.post('/api/stop')
    def stop():
        runtime.emergency_stop()
        return runtime.snapshot()

    @app.post('/api/recording')
    def recording(request:RecordingRequest):
        try: return runtime.recording(request.enabled)
        except RuntimeError as exc: raise HTTPException(409,str(exc)) from exc

    @app.post('/api/clear-fault')
    def clear_fault(request:FaultClearance):
        try: return runtime.clear_physical_fault(request.confirmed)
        except PermissionError as exc: raise HTTPException(403,str(exc)) from exc
        except RuntimeError as exc: raise HTTPException(409,str(exc)) from exc

    @app.get('/api/frame/{name}')
    def frame(name:str):
        with runtime.lock: image=runtime.images.get(name)
        if image is None: return Response(status_code=204)
        return Response(image,media_type='image/jpeg',headers={'Cache-Control':'no-store'})

    @app.get('/api/stream/{name}')
    def stream(name:str):
        if name not in {'original','overlay','semantic','overview'}:
            raise HTTPException(404,'Unknown camera view')
        return StreamingResponse(runtime.stream(name),media_type='multipart/x-mixed-replace; boundary=frame',
                                 headers={'Cache-Control':'no-store','X-Accel-Buffering':'no'})

    @app.get('/api/history')
    def history():
        result=[]
        for path in sorted((root/'recordings').glob('*/session.json'),reverse=True):
            try:
                record=json.loads(path.read_text())
                row={k:record[k] for k in ('session_id','accepted_frames','written_frames','error','source_format')}
                row['files']=[name for name in ('original.mp4','original.nut','overlay.mp4','telemetry.csv','session.json')
                              if (path.parent/name).is_file()]
                result.append(row)
            except (ValueError,KeyError,OSError): continue
        return result[:50]

    @app.get('/api/sessions/{session_id}/files/{name}')
    def download(session_id:str,name:str):
        if not re.fullmatch(r'\d{8}_\d{6}_[0-9a-f]{8}',session_id): raise HTTPException(404,'Unknown session')
        if name not in {'original.mp4','original.nut','overlay.mp4','telemetry.csv','diagnostics.jsonl',
                        'session.json','original.bitstream.json','external_sync.json'}:
            raise HTTPException(404,'Unknown artifact')
        directory=(root/'recordings'/session_id).resolve()
        if not directory.is_relative_to((root/'recordings').resolve()) or not (directory/'session.json').is_file():
            raise HTTPException(404,'Session has not finalized')
        path=(directory/name).resolve()
        if not path.is_relative_to(directory) or not path.is_file(): raise HTTPException(404,'Artifact not found')
        return FileResponse(path,filename=name)

    return app
