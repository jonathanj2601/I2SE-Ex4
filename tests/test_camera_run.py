from fractions import Fraction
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
