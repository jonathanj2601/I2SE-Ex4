"""Camera-only orchestration with optional separately authorized actuator process.

Constructing this module opens no camera and creates no motor sender. Factories
allow the complete pipeline to be tested with local video and journal actuators.
"""
from dataclasses import fields
import sys
import cv2
import time

from .acquisition.live import LatestFrames
from .perception.vision import RoadPerception
from .perception.overlay import annotate,semantic_view
from .recording.coordinator import RecordingCoordinator
from .recording.session import RecordingFrame
from .recording.aligned import DecisionTimeline


class CameraRun:
    def __init__(self,reader,controller,recording_root,*,actuator_factory=None,
                 undistorter=None,on_status=None,on_images=None,on_sync=None,rotation=0,
                 perception_horizon=.50):
        self.reader,self.controller,self.recording_root=reader,controller,recording_root
        self.actuator_factory,self.undistorter=actuator_factory,undistorter
        self.on_status=on_status or (lambda **_:None)
        self.on_images=on_images or (lambda _:None)
        self.on_sync=on_sync or (lambda:None)
        self.actuator=None
        if rotation not in {0,180}: raise ValueError('Driving orientation must be upright or a verified 180-degree correction')
        self.rotation=rotation
        self.perception_horizon=perception_horizon

    def emergency_stop(self):
        if self.actuator: self.actuator.stop()

    def prepare_image(self,image):
        if self.undistorter: image=self.undistorter.apply(image)
        return cv2.rotate(image,cv2.ROTATE_180) if self.rotation else image

    def run(self,stop_event,*,duration=60,countdown=3,record_requested=lambda:True,arm_confirmed=False):
        if self.actuator_factory is not None and not arm_confirmed:
            raise PermissionError('A deliberate per-run physical arming confirmation is required')
        if stop_event.is_set(): return
        capture=LatestFrames(self.reader)
        timeline=DecisionTimeline()
        recordings=None
        vision=RoadPerception(image_to_ground=self.controller.homography,horizon=self.perception_horizon)
        last_id=-1;previous_pts=None;skipped=0;frames=0
        missing_pts=nonincreasing_pts=0
        try:
            if self.actuator_factory:
                self.actuator=self.actuator_factory();self.actuator.start()
            if stop_event.is_set(): return
            self.on_status(stage='opening',camera_waiting=True)
            capture.start(paused=True)
            recordings=RecordingCoordinator(self.recording_root,self.reader,timeline=timeline,frame_transform=self.prepare_image)
            if record_requested(): recordings.start({'mode':'physical-race' if self.actuator_factory else 'camera-preview',
                                                       'source':dict(self.reader.info),
                                                       'perception':{'width':vision.width,'horizon':vision.horizon,
                                                                     'crop_processing':vision.crop_processing},
                                                       'controller':dict(vars(self.controller.config)),
                                                       'controller_max_throttle':self.controller.config.max_throttle})
            capture.resume()
            # Drain and record pre-roll during countdown; never accumulate three
            # seconds of RTSP backlog before starting the actual control loop.
            countdown_until=time.monotonic()+max(0,countdown)
            session_started=time.monotonic()
            race_started=None;first_pts=None;unknown_since=None
            last_frame_at=time.monotonic()
            while not stop_event.is_set():
                if record_requested() and not recordings.active:
                    recordings.start({'mode':'camera','source':dict(self.reader.info)})
                elif not record_requested() and recordings.active: recordings.stop()
                try:
                    frame=capture.get(last_id,.20)
                except TimeoutError:
                    # Opening RTSP/probing and receipt of the first decoded frame
                    # are separate operations. A preview has no motor deadline;
                    # an armed run still fails immediately at the 200 ms limit.
                    if self.actuator_factory and race_started is not None:
                        raise
                    if time.monotonic()-last_frame_at>self.reader.read_timeout+1:
                        raise TimeoutError('No decoded camera frames within the camera read deadline') from None
                    self.on_status(camera_waiting=True)
                    if not self.actuator_factory and time.monotonic()-session_started>=duration: break
                    continue
                stamp=frame.stamp
                last_frame_at=time.monotonic()
                skipped+=max(0,stamp.frame_id-last_id-1) if last_id>=0 else 0
                last_id=stamp.frame_id;frames+=1
                bad_pts=stamp.pts_s is None or previous_pts is not None and stamp.pts_s<=previous_pts
                if bad_pts:
                    missing_pts+=int(stamp.pts_s is None)
                    nonincreasing_pts+=int(stamp.pts_s is not None)
                    if self.actuator_factory and race_started is not None:
                        raise RuntimeError('Missing or discontinuous source timestamps during armed driving')
                    # Real camera diagnostics show an untimed first frame. Do
                    # not invent source timestamps or pass it to perception/CSV.
                    # Preview remains visible; driving stays disarmed until a
                    # new stable timed sequence has actually been observed.
                    vision.reset()
                    previous_pts=None
                    self.on_images({'original':frame.image,'overlay':frame.image,'semantic':None})
                    self.on_status(camera_waiting=True,frames=frames,source_pts_s=stamp.pts_s,
                        source_missing_pts=missing_pts,source_nonincreasing_pts=nonincreasing_pts,
                        timestamp_warning='Untimed/nonincreasing frame excluded from perception and recording',
                        safety_state='disarmed')
                    if not self.actuator_factory and time.monotonic()-session_started>=duration: break
                    if self.actuator_factory and time.monotonic()-session_started>max(10,countdown+5):
                        raise TimeoutError('Preflight did not obtain valid source timestamps')
                    continue
                previous_pts=stamp.pts_s
                if first_pts is None: first_pts=stamp.pts_s
                now_ns=time.monotonic_ns()
                if now_ns-stamp.received_ns>200_000_000:
                    raise TimeoutError('Camera frame exceeded the freshness deadline')
                image=self.prepare_image(frame.image)
                observation=vision.process(image,stamp.frame_id,stamp.pts_s)
                # Commands of the countdown are never sent; do not count them as driving.
                if race_started is None and hasattr(self.controller,'forget_commands'): self.controller.forget_commands()
                plan=self.controller.plan(observation,time.monotonic_ns())
                remaining=max(0,countdown_until-time.monotonic())
                waiting_keyframe=recordings.snapshot()['recording_waiting_keyframe']
                if race_started is None and remaining==0 and not waiting_keyframe and capture.timing_stable:
                    if self.actuator_factory is None or observation.state in {'measured','inferred'}:
                        if self.actuator_factory:
                            self.actuator.arm(operator_confirmed=True)
                        race_started=time.monotonic()
                        sync=recordings.mark_sync('countdown-zero')
                        if sync is not None: sync.update(source_frame_id=stamp.frame_id,source_pts_s=stamp.pts_s)
                        self.on_sync()
                active=race_started is not None
                if self.actuator and active:
                    self.actuator.submit(plan.command,stamp.received_ns)
                    safety=self.actuator.snapshot()
                    if safety['state']=='fault': raise RuntimeError('Actuator fault: '+safety['reason'])
                    if safety['state']=='stopped': break
                    # A controller that bounds a loss itself, by time and by measured
                    # distance, stops first. Its neutral is already submitted here.
                    if plan.reason=='track-lost': raise RuntimeError('Persistent loss of reliable track evidence')
                    if plan.reason=='stalled': raise RuntimeError('The car does not move at the throttle limit')
                    if observation.state in {'unknown','predicted'}:
                        if unknown_since is None: unknown_since=time.monotonic()
                        if time.monotonic()-unknown_since>getattr(self.controller,'loss_limit_s',.30):
                            raise RuntimeError('Persistent loss of reliable track evidence')
                    else: unknown_since=None
                if not active or self.actuator_factory is None:
                    from .models import DriveCommand
                    from .control.predictive import ControlPlan
                    plan=ControlPlan(DriveCommand.neutral(time.monotonic_ns()),plan.target,plan.curvature_proxy,
                                     'camera-only' if self.actuator_factory is None else 'disarmed-preroll',
                                     trajectory=plan.trajectory)
                wire_status=self.actuator.snapshot() if self.actuator else {}
                if wire_status.get('transmitted_ns') is not None:
                    # The latest completed UDP send may precede this decision;
                    # retain its own timestamp rather than misalign it to CSV.
                    observation.evidence['last_udp_send']={key:wire_status[key] for key in
                        ('transmitted_ns','transmitted_throttle_byte','transmitted_wheel_byte')}
                timeline.publish(observation,plan,stamp.pts_s,'running' if active else 'preroll')
                overlay=annotate(frame.image,observation,plan,time_s=stamp.pts_s-first_pts,frame_id=stamp.frame_id)
                # If the lens is corrected, draw geometry on that corrected view;
                # the untouched native frame remains the source master.
                if self.undistorter or self.rotation: overlay=annotate(image,observation,plan,time_s=stamp.pts_s-first_pts,frame_id=stamp.frame_id)
                if recordings.active and recordings.timeline is None:
                    diagnostics={f.name:getattr(observation,f.name) for f in fields(observation) if f.name!='semantic'}
                    diagnostics.update(received_ns=stamp.received_ns,decision_ns=time.monotonic_ns(),
                                       target_speed_mps=plan.target_speed_mps,model_speed_mps=plan.model_speed_mps,
                                       stopping_distance_m=plan.stopping_distance_m,control_method=plan.method,
                                       phase='running' if active else 'preroll')
                    recordings.submit(RecordingFrame(stamp.frame_id,stamp.pts_s,frame.image,overlay,
                            50+50*plan.command.steering,100*plan.command.throttle,diagnostics,frame.duration_s))
                self.on_images({'original':frame.image,'overlay':overlay,'semantic':semantic_view(observation,plan)})
                elapsed=time.monotonic()-race_started if active else 0.
                self.on_status(stage='running' if active else 'countdown',countdown=int(remaining+.999),
                    frames=frames,elapsed_s=elapsed,confidence=observation.confidence,observation=observation.state,
                    polarity=observation.polarity,processing_ms=observation.processing_ms,
                    perception_reason=observation.reason,
                    perception_width=vision.width,perception_horizon=vision.horizon,
                    preflight_camera_ready=capture.timing_stable,
                    preflight_track_ready=observation.state in {'measured','inferred'},
                    wheel=50+50*plan.command.steering,speed=100*plan.command.throttle,
                    safety_state=self.actuator.snapshot()['state'] if self.actuator else 'disarmed',
                    frame_age_ms=(time.monotonic_ns()-stamp.received_ns)/1e6,
                    source_cadence_ratio=capture.cadence_ratio,
                    camera_waiting=False,source_pts_s=stamp.pts_s,
                    source_missing_pts=missing_pts,source_nonincreasing_pts=nonincreasing_pts,
                    timestamp_warning=None,
                    transmitted_throttle_byte=wire_status.get('transmitted_throttle_byte'),
                    transmitted_wheel_byte=wire_status.get('transmitted_wheel_byte'),
                    transmitted_ns=wire_status.get('transmitted_ns'),
                    decoded_frames=capture.decoded_frames,skipped_control_frames=skipped,**recordings.snapshot())
                if active and elapsed>=duration: break
                if not self.actuator_factory and time.monotonic()-session_started>=duration: break
                if self.actuator_factory and not active and time.monotonic()-session_started>max(10,countdown+5):
                    raise TimeoutError('Preflight did not obtain stable camera timing and reliable track evidence: '
                        f'camera_timing_stable={capture.timing_stable}, track={observation.state}, '
                        f'reason={observation.reason or "none"}, waiting_keyframe={waiting_keyframe}')
        except Exception as exc:
            if recordings and recordings.session:
                recordings.session.metadata['run_error']=f'{type(exc).__name__}: {exc}'
            raise
        finally:
            self.emergency_stop()
            timeline.close()
            cleanup_errors=[]
            if recordings: self.on_status(stage='finalizing',recording=False)
            for close in ([self.actuator.close] if self.actuator else [])+[capture.close]+([recordings.close] if recordings else []):
                try: close()
                except Exception as exc: cleanup_errors.append(str(exc))
            if cleanup_errors:
                original=sys.exception()
                if original is not None: original.add_note('; '.join(cleanup_errors))
                else: raise RuntimeError('; '.join(cleanup_errors))
