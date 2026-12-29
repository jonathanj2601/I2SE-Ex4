from fractions import Fraction
from dataclasses import replace
import json
import threading
import time

import av
import pytest

from media_factory import make_video
from test_perception import road
from racecar.acquisition.live import LatestFrames
from racecar.acquisition.video import VideoReader
from racecar.control.predictive import PredictiveController
from racecar.hardware.process import ActuatorProcess
from racecar.physical import CameraRun
from racecar.recording.verify import verify_session


def road_video(path,count=50):
    with av.open(str(path),'w') as output:
        stream=output.add_stream('libx264',rate=20)
        stream.codec_context.width=640;stream.codec_context.height=360
        stream.codec_context.pix_fmt='yuv420p'
        stream.codec_context.options={'preset':'ultrafast','bf':'0'}
        stream.codec_context.time_base=Fraction(1,1000)
        for i in range(count):
            frame=av.VideoFrame.from_ndarray(road('white'),format='bgr24')
            frame.pts=i*50;frame.time_base=Fraction(1,1000)
            for packet in stream.encode(frame): output.mux(packet)
        for packet in stream.encode(): output.mux(packet)
    return path


def test_slow_consumer_receives_latest_frame_without_backlog(tmp_path):
    path=make_video(tmp_path/'input.mp4',count=100)
    capture=LatestFrames(VideoReader(str(path)),pace_local=False)
    capture.start()
    try:
        deadline=time.monotonic()+5
        while not capture.done and time.monotonic()<deadline: time.sleep(.01)
        frame=capture.get()
        assert capture.decoded_frames==100 and frame.stamp.frame_id==99
        with pytest.raises(EOFError): capture.get(after_id=99)
    finally: capture.close()


def test_camera_only_pipeline_records_and_never_initializes_actuators(tmp_path):
    path=road_video(tmp_path/'input.mp4')
    stop=threading.Event();statuses=[]
    def update(**status):
        statuses.append(status)
        if status.get('frames',0)>=10: stop.set()
    runner=CameraRun(VideoReader(str(path)),PredictiveController(),tmp_path/'recordings',on_status=update)
    runner.run(stop,countdown=0,duration=1)
    assert runner.actuator is None
    assert any(s.get('stage')=='running' for s in statuses)
    assert all(s.get('speed',0)==0 for s in statuses)
    session=next((tmp_path/'recordings').iterdir())
    assert verify_session(session)['valid']
    assert statuses[-1]['stage']=='finalizing'


def test_camera_pipeline_and_independent_journal_actuator_end_to_end(tmp_path):
    path=road_video(tmp_path/'input.mp4')
    log=tmp_path/'journal.jsonl'
    runner=CameraRun(VideoReader(str(path)),PredictiveController(),tmp_path/'recordings',
                    actuator_factory=lambda:ActuatorProcess(journal=log,race_duration_s=2))
    runner.run(threading.Event(),countdown=0,duration=.25,arm_confirmed=True)
    rows=[json.loads(line) for line in log.read_text().splitlines()]
    assert any(row['throttle']>0 for row in rows)
    assert rows[-1]['throttle']==0
    session=next((tmp_path/'recordings').iterdir())
    assert verify_session(session)['valid']


def test_motion_factory_cannot_run_without_per_run_arming(tmp_path):
    calls=[]
    runner=CameraRun(VideoReader(str(make_video(tmp_path/'input.mp4'))),PredictiveController(),tmp_path,
                    actuator_factory=lambda:calls.append('called'))
    with pytest.raises(PermissionError): runner.run(threading.Event(),arm_confirmed=False)
    assert calls==[]


def test_slow_control_still_records_every_native_source_frame(tmp_path):
    path=road_video(tmp_path/'input.mp4',count=45)
    class SlowControl(PredictiveController):
        def plan(self,*args,**kwargs):
            time.sleep(.085)
            return super().plan(*args,**kwargs)
    statuses=[]
    runner=CameraRun(VideoReader(str(path)),SlowControl(),tmp_path/'recordings',on_status=lambda **s:statuses.append(s))
    runner.run(threading.Event(),countdown=0,duration=1.2)
    session=next((tmp_path/'recordings').iterdir())
    result=verify_session(session)
    assert result['valid'] and result['frames']==result['original_frames']
    assert result['frames']>max(s.get('frames',0) for s in statuses)
    assert any(s.get('skipped_control_frames',0)>0 for s in statuses)


def test_hevc_controlled_stop_drains_reordered_frames_into_csv(tmp_path):
    path=make_video(tmp_path/'input.mp4',codec='libx265',count=30)
    runner=CameraRun(VideoReader(str(path)),PredictiveController(),tmp_path/'recordings')
    runner.run(threading.Event(),countdown=0,duration=.55)
    session=next((tmp_path/'recordings').iterdir())
    result=verify_session(session)
    assert result['valid'],result
    assert result['frames']==result['original_frames'],result

class LiveCameraFixture:
    """No sockets: reproduce the owner's untimed RTSP startup and delayed decode."""
    is_network=True
    open_timeout=.5
    read_timeout=.5
    frame_sink=None
    packet_sink=None
    info={'codec':'h264'}

    def __init__(self,*,initial_delay=0,late_missing=False,duplicate=False):
        self.initial_delay=initial_delay
        self.late_missing=late_missing
        self.duplicate=duplicate

    def __enter__(self): return self
    def __exit__(self,*_): pass

    def __iter__(self):
        from racecar.acquisition.video import DecodedFrame
        from racecar.models import FrameStamp
        time.sleep(self.initial_delay)
        for i in range(100):
            if self.stop_requested.is_set(): return
            time.sleep(.04)
            pts=None if i==0 or self.late_missing and i==24 else i*.04
            if self.duplicate and i==14: pts=13*.04
            yield DecodedFrame(road('white'),FrameStamp(i,pts,time.monotonic_ns()),0,0,.04)


def test_live_preview_accepts_untimed_startup_and_slow_first_frame(tmp_path):
    statuses=[]
    runner=CameraRun(LiveCameraFixture(initial_delay=.35),PredictiveController(),tmp_path,
                     on_status=lambda **s:statuses.append(s))
    runner.run(threading.Event(),duration=1.1,countdown=0,record_requested=lambda:False)
    assert runner.actuator is None
    assert any(s.get('source_missing_pts')==1 for s in statuses)
    assert any(s.get('stage')=='running' for s in statuses)
    assert all(s.get('speed',0)==0 for s in statuses)
    assert not list(tmp_path.iterdir())


def test_preview_recovers_from_duplicate_pts_without_fabricating_times(tmp_path):
    statuses=[]
    runner=CameraRun(LiveCameraFixture(duplicate=True),PredictiveController(),tmp_path,
                     on_status=lambda **s:statuses.append(s))
    runner.run(threading.Event(),duration=1,countdown=0,record_requested=lambda:False)
    assert any(s.get('source_nonincreasing_pts')==1 for s in statuses)
    assert any(s.get('source_nonincreasing_pts')==1 and s.get('camera_waiting') is False for s in statuses)


def test_armed_run_still_stops_on_missing_source_timestamp(tmp_path):
    class JournalOnlyActuator:
        state='disarmed'
        closed=False
        def start(self): pass
        def arm(self,**_): self.state='running'
        def submit(self,*_): pass
        def snapshot(self): return {'state':self.state}
        def stop(self): self.state='stopped'
        def close(self): self.stop();self.closed=True
    actuator=JournalOnlyActuator()
    runner=CameraRun(LiveCameraFixture(late_missing=True),PredictiveController(),tmp_path,
                     actuator_factory=lambda:actuator)
    with pytest.raises(RuntimeError,match='timestamps during armed driving'):
        runner.run(threading.Event(),duration=2,countdown=0,record_requested=lambda:False,arm_confirmed=True)
    assert actuator.closed and actuator.state=='stopped'


def test_cadence_loses_validity_on_missing_pts_and_recovers():
    source=LiveCameraFixture(late_missing=True)
    capture=LatestFrames(source)
    capture.start()
    stable=False;invalid=False;recovered=False;last=-1
    try:
        while last<34:
            frame=capture.get(last,timeout=1)
            last=frame.stamp.frame_id
            if 10<=last<24: stable|=capture.timing_stable
            if last==24: invalid=not capture.timing_stable
            if last>=33: recovered|=capture.timing_stable
    finally: capture.close()
    assert stable and invalid and recovered


def test_recording_reports_untimed_decoded_prefix_without_inventing_pts(tmp_path):
    from racecar.models import FrameStamp
    class UntimedFirstFrame(VideoReader):
        def __iter__(self):
            for frame in super().__iter__():
                if frame.stamp.frame_id==0:
                    frame.stamp=FrameStamp(0,None,frame.stamp.received_ns)
                yield frame
    path=road_video(tmp_path/'input.mp4',count=30)
    runner=CameraRun(UntimedFirstFrame(str(path)),PredictiveController(),tmp_path/'recordings')
    runner.run(threading.Event(),duration=.7,countdown=0)
    session=next((tmp_path/'recordings').iterdir())
    report=json.loads((session/'session.json').read_text())
    assert report['metadata']['untimed_startup_frames_excluded']==1
    diagnostics=[json.loads(line) for line in (session/'diagnostics.jsonl').read_text().splitlines()]
    assert diagnostics and diagnostics[0]['frame']>0 and diagnostics[0]['source_pts_s']>0
    assert verify_session(session)['valid']


def test_armed_run_keeps_short_frame_gap_deadline(tmp_path):
    class GappedCamera(LiveCameraFixture):
        def __iter__(self):
            for frame in super().__iter__():
                if frame.stamp.frame_id==24: time.sleep(.4)
                yield frame
    class JournalOnlyActuator:
        state='disarmed'
        closed=False
        def start(self): pass
        def arm(self,**_): self.state='running'
        def submit(self,*_): pass
        def snapshot(self): return {'state':self.state}
        def stop(self): self.state='stopped'
        def close(self): self.stop();self.closed=True
    actuator=JournalOnlyActuator()
    runner=CameraRun(GappedCamera(),PredictiveController(),tmp_path,actuator_factory=lambda:actuator)
    with pytest.raises(TimeoutError,match='fresh camera frame'):
        runner.run(threading.Event(),duration=2,countdown=0,record_requested=lambda:False,arm_confirmed=True)
    assert actuator.closed and actuator.state=='stopped'


def test_armed_floor_controller_faults_soon_after_the_road_disappears(tmp_path):
    import numpy as np
    from racecar.control.floor import FloorController
    class VanishingRoad(LiveCameraFixture):
        def __iter__(self):
            for frame in super().__iter__():
                yield frame if frame.stamp.frame_id<30 else replace(frame,image=np.full_like(frame.image,90))
    class RecordingActuator:
        state='disarmed';commands=[]
        def start(self): pass
        def arm(self,**_): self.state='running'
        def submit(self,command,_): self.commands.append((time.monotonic(),command.throttle))
        def snapshot(self): return {'state':self.state}
        def stop(self): self.state='stopped'
        def close(self): self.stop()
    actuator=RecordingActuator()
    runner=CameraRun(VanishingRoad(),FloorController(),tmp_path,actuator_factory=lambda:actuator)
    with pytest.raises(RuntimeError,match='Persistent loss'):
        runner.run(threading.Event(),duration=10,countdown=0,record_requested=lambda:False,arm_confirmed=True)
    assert any(throttle>0 for _,throttle in actuator.commands)
    assert actuator.commands[-1][1]==0 and actuator.state=='stopped'


def test_csv_keeps_a_held_command_until_it_expires():
    from racecar.control.predictive import ControlPlan
    from racecar.models import DriveCommand,FrameStamp
    from racecar.perception.vision import RoadObservation
    from racecar.recording.aligned import AlignedFrameRecorder,DecisionTimeline
    import numpy as np
    from types import SimpleNamespace
    ms=1_000_000;rows=[]
    session=SimpleNamespace(submit=rows.append,metadata={},error=None)
    timeline=DecisionTimeline()
    # Decided 60 ms after frame 0 arrived, i.e. just after frame 1 arrived.
    command=DriveCommand(.4,.8,1060*ms,1210*ms)
    timeline.publish(RoadObservation(0,'measured',.9,'dark-markings'),ControlPlan(command,None,0.,'floor-pursuit'),0.,'running')
    writer=AlignedFrameRecorder(session,None,timeline)
    for i in (1,2,3,6):
        writer.submit(SimpleNamespace(stamp=FrameStamp(i,i*.04,(1000+40*i)*ms),duration_s=.04,
                                      image=np.zeros((90,160,3),np.uint8)))
    writer.close()
    assert [round(row.speed) for row in rows]==[80,80,80,0]
    assert [round(row.wheel) for row in rows]==[70,70,70,50]
