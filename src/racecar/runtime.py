"""Local run orchestration. Physical motion remains locked pending verification."""
from dataclasses import fields
from pathlib import Path
from queue import Queue,Empty,Full
import threading
import time
import json

import cv2

from .acquisition.video import VideoReader,validate_source
from .control.predictive import PredictiveController,ControllerConfig
from .control.floor import FloorConfig,FloorController,steering_range,target_speeds
from .hardware.safety import SafetySupervisor,MockActuator
from .models import DriveCommand
from .perception.vision import RoadPerception
from .perception.overlay import annotate,semantic_view
from .recording.session import RecordingFrame
from .recording.coordinator import RecordingCoordinator
from .simulation.world import TrackWorld,SimConfig
from .physical import CameraRun


PREVIEW_S=.10  # Dashboard pictures while racing; perception and recording use every frame.


def request_full_speed():
    """Ask Windows not to move this process to its power-saving mode.

    Windows may do that to a console hidden behind the browser. Forcing that mode
    on the owner's laptop raised perception from 14 to 70 ms per picture.
    """
    import sys
    if sys.platform!='win32': return False
    import ctypes
    from ctypes import wintypes

    class Throttling(ctypes.Structure): _fields_=[(name,wintypes.ULONG) for name in ('version','control','state')]
    kernel=ctypes.WinDLL('kernel32');kernel.GetCurrentProcess.restype=wintypes.HANDLE
    kernel.SetProcessInformation.argtypes=(wintypes.HANDLE,ctypes.c_int,ctypes.c_void_p,wintypes.DWORD)
    kernel.SetPriorityClass.argtypes=(wintypes.HANDLE,wintypes.DWORD)
    process=kernel.GetCurrentProcess();never=Throttling(1,1,0)  # Execution speed: never throttled.
    unthrottled=kernel.SetProcessInformation(process,4,ctypes.byref(never),ctypes.sizeof(never))
    return bool(unthrottled) and bool(kernel.SetPriorityClass(process,0x8000))  # Above normal.


class RuntimeService:
    def __init__(self,root,*,camera_source=None,allow_network=False,physical_profile=None,
                 allow_motors=False,operator_present=False):
        cv2.setNumThreads(1)
        self.root=Path(root).resolve()
        self.lock=threading.RLock()
        self.lifecycle_lock=threading.Lock()
        self.frame_condition=threading.Condition(self.lock)
        self.status={'stage':'idle','mode':None,'safety_state':'disarmed','physical_verified':False,'frames':0}
        self.images={}
        self.image_sequence=0;self.previewed=0.
        self.sync_serial=0
        self.worker=None
        self.stop_event=threading.Event()
        self.preview_stop=threading.Event()
        self.previews=Queue(maxsize=1)
        self.encoder=threading.Thread(target=self._encode,daemon=True)
        self.encoder.start()
        self.supervisor=None
        self.record_requested=False
        self.camera_source,self.allow_network=camera_source,allow_network
        self.physical_profile=physical_profile
        self.allow_motors,self.operator_present=allow_motors,operator_present
        self.camera_run=None
        self.physical_fault_latched=False
        self._update(camera_available=bool(camera_source),motion_enabled=allow_motors and operator_present)

    def snapshot(self):
        with self.lock: return dict(self.status)

    def _update(self,**values):
        with self.lock: self.status.update(values)

    def _encode(self):
        while not self.preview_stop.is_set():
            try: images=self.previews.get(timeout=.1)
            except Empty: continue
            encoded={}
            for name,image in images.items():
                if image is None: continue
                if image.shape[1]>960:
                    scale=960/image.shape[1]
                    image=cv2.resize(image,(960,round(image.shape[0]*scale)))
                okay,jpeg=cv2.imencode('.jpg',image,[cv2.IMWRITE_JPEG_QUALITY,78])
                if okay: encoded[name]=jpeg.tobytes()
            with self.frame_condition:
                self.images.update(encoded)
                self.image_sequence+=1
                self.frame_condition.notify_all()

    def _preview(self,images):
        if self.status.get('mode')=='physical-race':
            if time.monotonic()-self.previewed<PREVIEW_S: return
            self.previewed=time.monotonic()
        try: self.previews.put_nowait(images)
        except Full:
            try: self.previews.get_nowait()
            except Empty: pass
            try: self.previews.put_nowait(images)
            except Full: pass

    def stream(self,name):
        previous=-1
        while not self.preview_stop.is_set():
            with self.frame_condition:
                ready=self.frame_condition.wait_for(
                    lambda:self.preview_stop.is_set() or name in self.images and self.image_sequence!=previous,
                    timeout=1)
                if self.preview_stop.is_set(): return
                if not ready: continue
                jpeg=self.images[name];previous=self.image_sequence
            yield b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '+str(len(jpeg)).encode()+b'\r\n\r\n'+jpeg+b'\r\n'

    def start(self,request):
        with self.lifecycle_lock: return self._start(request)

    def _start(self,request):
        mode=request['mode']
        if mode not in {'simulation','replay','camera-preview','physical-race'}:
            raise ValueError('Unknown run mode')
        if mode in {'camera-preview','physical-race'}:
            if not self.camera_source: raise PermissionError('Launch with an explicitly authorized camera source first')
            validate_source(self.camera_source,self.allow_network)
            if mode=='physical-race':
                if (not self.allow_motors or not self.operator_present or not self.physical_profile or
                        request.get('arm_ack')!='ARM REAL CAR'):
                    raise PermissionError('Physical racing requires server authorization, operator presence and ARM REAL CAR')
                if self.physical_fault_latched:
                    raise PermissionError('Physical fault is latched; explicitly clear it before rearming')
                from .hardware.transport import load_verified_profile
                load_verified_profile(self.physical_profile)
        if self.worker and self.worker.is_alive():
            raise RuntimeError('A run is active; stop it before starting another')
        if request['mode']=='replay':
            source=(self.root/request.get('source','')).resolve()
            if not source.is_relative_to(self.root) or not source.is_file() or source.suffix.lower() not in {'.mp4','.mkv','.nut','.avi'}:
                raise ValueError('Select a local project video from the source list')
            request={**request,'source':str(source)}
        self.stop_event.clear()
        with self.frame_condition: self.images.clear()
        self.record_requested=request.get('record',True)
        self._update(stage='starting',mode=request['mode'],frames=0,error=None,laps=0,
                     off_track_events=0,elapsed_s=0,recording=False,safety_state='disarmed',
                     transmitted_throttle_byte=None,transmitted_wheel_byte=None,controller_max_throttle=None)
        self.worker=threading.Thread(target=self._run_camera if mode in {'camera-preview','physical-race'} else self._run,
                                     args=(request,),daemon=True)
        self.worker.start()
        return self.snapshot()

    def recording(self,enabled):
        with self.lock:
            if self.status['stage'] not in {'running','countdown'}:
                raise RuntimeError('Start a run before changing recording')
            self.record_requested=enabled
        return self.snapshot()

    def emergency_stop(self):
        with self.lifecycle_lock:
            self.stop_event.set()
            if self.camera_run: self.camera_run.emergency_stop()
            if self.supervisor: self.supervisor.stop('operator-stop')
            active=self.worker is not None and self.worker.is_alive()
            stage='stopping' if active else ('fault' if self.physical_fault_latched else 'finished')
            self._update(stage=stage,safety_state='fault' if self.physical_fault_latched else 'stopped')

    def clear_physical_fault(self,confirmed=False):
        if not confirmed: raise PermissionError('Explicit fault clearance is required')
        with self.lifecycle_lock:
            if self.worker and self.worker.is_alive(): raise RuntimeError('Wait until the run has stopped')
            self.physical_fault_latched=False
            self._update(stage='idle',safety_state='disarmed',fault_latched=False,error=None)
        return self.snapshot()

    def _sync(self):
        self.sync_serial+=1
        self._update(sync_serial=self.sync_serial,sync_monotonic_ns=time.monotonic_ns())

    def _run_camera(self,request):
        try:
            physical=request['mode']=='physical-race'
            actuator_factory=None;undistorter=None
            # A camera-only preview uses the same explicit perception setting
            # as driving; reading it grants no motor authorization.
            profile=json.loads(Path(self.physical_profile).read_text(encoding='utf-8-sig')) if self.physical_profile else {}
            controller=FloorController()
            if physical:
                from .hardware.process import ActuatorProcess
                from .hardware.transport import load_verified_profile
                from .calibration.camera import LensCalibration,Undistorter
                profile,calibration,_=load_verified_profile(self.physical_profile)
                if profile.get('control_mode','image')=='metric':
                    required={'max_speed_mps','braking_mps2','lateral_accel_mps2','wheelbase_m',
                              'max_steering_rad','response_tau_s','transport_latency_s','max_throttle'}
                    dynamics=profile['controller_calibration']
                    if not required.issubset(dynamics): raise ValueError('Measured physical dynamics calibration is incomplete')
                    config=ControllerConfig(**{**dynamics,'max_throttle':min(dynamics['max_throttle'],request.get('max_throttle',.3))})
                    lens_path=(self.root/profile['lens_calibration']).resolve()
                    ground_path=(self.root/profile['ground_calibration']).resolve()
                    if not lens_path.is_relative_to(self.root) or not ground_path.is_relative_to(self.root):
                        raise ValueError('Physical calibration must belong to this project')
                    undistorter=Undistorter(LensCalibration.load(lens_path))
                    ground=json.loads(ground_path.read_text(encoding='utf-8'))['image_to_ground']
                    controller=PredictiveController(config,ground)
                else:
                    limit=min(float(profile.get('race_throttle_limit',.35)),request.get('max_throttle',.3))
                    controller=FloorController(FloorConfig(max_throttle=limit,
                        **steering_range(calibration,**profile.get('steering_response',{})),**target_speeds(profile)))
                actuator_factory=lambda:ActuatorProcess(profile=self.physical_profile,authorized=True,
                    operator_present=self.operator_present,arm_ack=request['arm_ack'],
                    race_duration_s=min(60,request.get('duration',60)))
            self.supervisor=None
            self._update(controller_max_throttle=controller.config.max_throttle)
            # Keep TCP/single-thread decode identical to the working standalone
            # diagnostic. Allow RTSP setup/jitter more time without relaxing the
            # independent 200 ms armed-frame/actuator freshness deadlines.
            reader=VideoReader(self.camera_source,allow_network=self.allow_network,
                               open_timeout=10.0,read_timeout=5.0)
            self.camera_run=CameraRun(reader,controller,self.root/'recordings',actuator_factory=actuator_factory,
                undistorter=undistorter,on_status=self._update,on_images=self._preview,on_sync=self._sync,
                rotation=profile.get('rotation',0) if physical else 0,
                perception_horizon=profile.get('perception_horizon',.50))
            self.camera_run.run(self.stop_event,duration=min(60,request.get('duration',60)) if physical else request.get('duration',60),
                countdown=request.get('countdown',3),record_requested=lambda:self.record_requested,arm_confirmed=physical)
            self._update(stage='finished',safety_state='stopped',speed=0,wheel=50,
                         transmitted_throttle_byte=None,transmitted_wheel_byte=None)
        except Exception as exc:
            if request['mode']=='physical-race': self.physical_fault_latched=True
            self._update(stage='fault',safety_state='fault',fault_latched=self.physical_fault_latched,
                         error=f'{type(exc).__name__}: {exc}')
        finally:
            self.camera_run=None
            self._update(recording=False)

    def _run(self,request):
        source=recordings=None
        safety_stop=threading.Event()
        safety_thread=None
        world=None
        mode=request['mode']
        try:
            if mode=='simulation':
                config=SimConfig(layout=request.get('layout','oval'),style=request.get('style','white'),seed=request.get('seed',1))
                world=TrackWorld(config)
                controller=PredictiveController(ControllerConfig(max_throttle=request.get('max_throttle',.4),
                                                wheelbase_m=config.wheelbase,max_steering_rad=config.max_steering),
                                                world.camera_calibration())
                actuator=MockActuator()
                self.supervisor=SafetySupervisor(actuator,race_duration_s=request.get('duration',60),
                                                clock=lambda:int((world.time+1)*1e9))
                safety_thread=threading.Thread(target=self.supervisor.run,args=(safety_stop,),daemon=True)
                self.supervisor.arm(operator_confirmed=True)
            else:
                source=VideoReader(request['source']);source.__enter__()
                decoder=iter(source)
                controller=FloorController()
                self.supervisor=None
            vision=RoadPerception(image_to_ground=controller.homography)
            countdown=request.get('countdown',3)
            for i in range(countdown,0,-1):
                self._update(stage='countdown',countdown=i)
                if self.stop_event.wait(1): return
            recordings=RecordingCoordinator(self.root/'recordings',source)
            if self.record_requested:
                recordings.start({'mode':mode,'request':request})
                recordings.mark_sync()
            self.sync_serial+=1
            self._update(stage='running',countdown=0,**recordings.snapshot(),
                         sync_serial=self.sync_serial,sync_monotonic_ns=time.monotonic_ns(),
                         safety_state='running' if world else 'disarmed')
            started=time.monotonic()
            pts_base=None
            frame_id=0
            while not self.stop_event.is_set():
                cycle=time.monotonic()
                if self.record_requested and not recordings.active:
                    recordings.start({'mode':mode,'request':request})
                elif not self.record_requested and recordings.active:
                    recordings.stop()
                recordings.check()
                if world:
                    image=world.camera();pts=world.time;duration=.05
                    received=int((world.time+1-world.config.camera_delay)*1e9)
                else:
                    try: frame=next(decoder)
                    except StopIteration: break
                    image,pts,received=frame.image,frame.stamp.pts_s,frame.stamp.received_ns
                    duration=frame.duration_s
                    if pts is None: raise RuntimeError('Source PTS missing; synchronized export is unavailable')
                if pts_base is None: pts_base=pts
                obs=vision.process(image,frame_id,pts)
                decision_ns=int((world.time+1)*1e9) if world else time.monotonic_ns()
                plan=controller.plan(obs,decision_ns)
                if self.supervisor:
                    if self.supervisor.state.value=='armed':
                        self.supervisor.start()
                    self.supervisor.submit(plan.command,received)
                    self.supervisor.tick()
                    if safety_thread.ident is None:
                        safety_thread.start()
                    if self.supervisor.state.value=='fault':
                        raise RuntimeError('Safety fault: '+self.supervisor.reason)
                overlay=annotate(image,obs,plan,time_s=pts-pts_base,frame_id=frame_id)
                if recordings.active:
                    diagnostic={f.name:getattr(obs,f.name) for f in fields(obs) if f.name!='semantic'}
                    recordings.submit(RecordingFrame(frame_id,pts,image,overlay,
                                                    50+50*plan.command.steering,100*plan.command.throttle,diagnostic,duration))
                images={'original':image,'overlay':overlay,'semantic':semantic_view(obs,plan)}
                metrics={}
                if world:
                    latest=actuator.commands[-1] if actuator.commands else DriveCommand.neutral(decision_ns)
                    world.step(latest.steering,latest.throttle,.05)
                    metrics=world.evaluation()  # Evaluation only, after the controller decision.
                    images['overview']=world.overview()
                self._preview(images)
                frame_id+=1
                self._update(frames=frame_id,elapsed_s=pts-pts_base,confidence=obs.confidence,
                             **recordings.snapshot(),
                             observation=obs.state,polarity=obs.polarity,processing_ms=obs.processing_ms,
                             wheel=50+50*plan.command.steering,speed=100*plan.command.throttle,
                             laps=metrics.get('valid_laps',0),off_track_events=metrics.get('off_track_events',0),
                             off_track=metrics.get('off_track',False),control_method=plan.method)
                if world and world.time>=request.get('duration',60): break
                if not world and time.monotonic()-started>=request.get('duration',60): break
                period=.05 if world else max(0,min(.2,(pts-pts_base)-(time.monotonic()-started)))
                self.stop_event.wait(max(0,period-(time.monotonic()-cycle)) if world else period)
        except Exception as exc:
            self._update(error=f'{type(exc).__name__}: {exc}',stage='fault',safety_state='fault')
        finally:
            safety_stop.set()
            if self.supervisor: self.supervisor.stop('run-finished')
            if safety_thread and safety_thread.is_alive(): safety_thread.join(timeout=1)
            if recordings:
                if self.snapshot()['stage']!='fault': self._update(stage='finalizing')
                try: recordings.close()
                except Exception as exc: self._update(error=str(exc),stage='fault')
            if source: source.__exit__(None,None,None)
            if self.snapshot()['stage']!='fault': self._update(stage='finished',safety_state='stopped')
            self._update(recording=False)

    def shutdown(self):
        self.emergency_stop()
        if self.worker: self.worker.join(timeout=50)
        self.preview_stop.set()
        with self.frame_condition: self.frame_condition.notify_all()
        self.encoder.join(timeout=2)
