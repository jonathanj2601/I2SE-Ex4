"""Opt-in regression on the owner's private real FPV; media never enters Git."""
import os
from pathlib import Path
import threading

import av
import pytest

from racecar.acquisition.video import VideoReader
from racecar.control.predictive import PredictiveController
from racecar.perception.vision import RoadPerception
from racecar.physical import CameraRun


@pytest.fixture
def real_source():
    value=os.environ.get('RACECAR_REAL_TRACK_VIDEO')
    if not value: pytest.skip('Set RACECAR_REAL_TRACK_VIDEO to the private stationary track recording')
    path=Path(value)
    assert path.is_file()
    return path


def test_real_near_square_dashes_acquire_without_changing_safety_thresholds(real_source):
    model=RoadPerception();states=[]
    with av.open(str(real_source)) as source:
        for i,frame in enumerate(source.decode(video=0)):
            obs=model.process(frame.to_ndarray(format='bgr24'),i,float(frame.pts*frame.time_base))
            states.append(obs.state)
            if i>=2:
                assert obs.state=='measured' and obs.confidence>=.58
                assert abs(obs.center[0][0]-.5)<.10
                assert obs.left and obs.right
                # In this labeled stationary clip the road starts below .62;
                # the background component clipped at the ROI is not a dash.
                assert all(y>.62 for _,y in obs.center)
                plan=PredictiveController().plan(obs,1_000_000_000+i*40_000_000)
                assert plan.curvature_proxy<.25  # Labeled straight: room blobs must not imply a U-turn.
            if i==23: break
    assert states[:2]==['unknown','unknown'] and len(states)==24


def test_real_video_passes_preflight_with_fake_actuator_only(real_source,tmp_path):
    class FakeActuator:
        state='disarmed'
        armed=False
        commands=[]
        def start(self): pass
        def arm(self,**_): self.state='running';self.armed=True
        def submit(self,command,*_): self.commands.append(command)
        def snapshot(self): return {'state':self.state}
        def stop(self): self.state='stopped'
        def close(self): self.stop()
    actuator=FakeActuator();stop=threading.Event();statuses=[]
    def update(**state):
        statuses.append(state)
        if state.get('stage')=='running': stop.set()
    runner=CameraRun(VideoReader(str(real_source)),PredictiveController(),tmp_path,
                     actuator_factory=lambda:actuator,on_status=update)
    runner.run(stop,countdown=0,duration=.5,record_requested=lambda:False,arm_confirmed=True)
    assert actuator.armed and any(c.throttle>0 for c in actuator.commands)
    assert actuator.state=='stopped'
    assert any(s.get('preflight_camera_ready') and s.get('preflight_track_ready') for s in statuses)


def test_cropped_filters_preserve_real_geometry_and_native_source(real_source):
    import numpy as np
    models=[RoadPerception(crop_processing=False),RoadPerception(crop_processing=True)]
    with av.open(str(real_source)) as source:
        for i,frame in enumerate(source.decode(video=0)):
            image=frame.to_ndarray(format='bgr24');original=image.copy()
            results=[m.process(image,i,float(frame.pts*frame.time_base)) for m in models]
            a,b=results
            assert a.state==b.state and abs(a.confidence-b.confidence)<1e-6
            np.testing.assert_allclose(a.center,b.center,atol=1e-6)
            np.testing.assert_array_equal(image,original)
            assert a.semantic.shape==b.semantic.shape==(360,640,3)
            if i==31: break
