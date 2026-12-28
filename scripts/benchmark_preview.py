"""Measure local MJPEG delivery using generated images, never a physical camera."""
from http.client import HTTPConnection
from pathlib import Path
import json
import sys
import threading
import time

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
import cv2
import numpy as np
from racecar.acquisition.camera import PreviewServer


def measure(duration=2,source_fps=25):
    server=PreviewServer(port=0)
    server.start()
    done=threading.Event()
    def produce():
        i=0
        while not done.is_set():
            frame=np.full((360,640,3),35,np.uint8)
            cv2.putText(frame,str(i),(80,180),cv2.FONT_HERSHEY_SIMPLEX,2,(220,220,220),3)
            _,jpeg=cv2.imencode('.jpg',frame)
            server.publish(jpeg.tobytes(),{'frames':i+1,'last_frame':i,'last_receive_ns':time.monotonic_ns()})
            i+=1
            done.wait(1/source_fps)
    thread=threading.Thread(target=produce,daemon=True);thread.start()
    connection=HTTPConnection('127.0.0.1',server.server.server_port,timeout=4)
    received=0;first=last=None
    try:
        connection.request('GET','/stream')
        response=connection.getresponse()
        assert response.status==200
        while True:
            line=response.readline()
            if not line: raise RuntimeError('Stream ended unexpectedly')
            if line.strip()!=b'--frame': continue
            headers={}
            while True:
                line=response.readline()
                if line==b'\r\n': break
                key,value=line.decode().split(':',1);headers[key.lower()]=value.strip()
            payload=response.read(int(headers['content-length']))
            if cv2.imdecode(np.frombuffer(payload,np.uint8),cv2.IMREAD_COLOR) is None:
                raise RuntimeError('Invalid JPEG')
            now=time.perf_counter();first=now if first is None else first;last=now
            received+=1
            if now-first>=duration: break
        return {'received_frames':received,'elapsed_s':last-first,'local_delivery_fps':(received-1)/(last-first),
                'producer_target_fps':source_fps,'server':server.metrics(),
                'scope':'Generated local stream; browser/physical retest required.'}
    finally:
        connection.close();done.set();thread.join(timeout=2);server.close()


if __name__=='__main__':
    result=measure()
    root=Path(__file__).resolve().parents[1]
    output=root/'reports'/'preview_fix';output.mkdir(parents=True,exist_ok=True)
    (output/'local_mjpeg_benchmark.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result,indent=2))
