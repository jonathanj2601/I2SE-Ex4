import numpy as np
import pytest

from racecar.simulation.world import SimConfig,TrackWorld


@pytest.mark.parametrize('style',['white','pink','dark'])
def test_camera_frames_and_action_dependent_motion(style):
    left=TrackWorld(SimConfig(style=style,command_delay=0,camera_delay=0))
    right=TrackWorld(SimConfig(style=style,command_delay=0,camera_delay=0))
    before=left.camera()
    for _ in range(30):
        left.step(-.4,.4)
        right.step(.4,.4)
    assert before.shape==(360,640,3)
    assert not np.array_equal(left.camera(),right.camera())
    assert np.linalg.norm(left.position-right.position)>.05


def test_delays_and_deterministic_reset():
    cfg=SimConfig(command_delay=.2)
    a,b=TrackWorld(cfg),TrackWorld(cfg)
    a.step(0,.4,.1)
    assert a.speed==0
    a.reset()
    np.testing.assert_array_equal(a.camera(),b.camera())
    assert np.linalg.det(a.camera_calibration())!=0


@pytest.mark.parametrize('layout',['oval','hairpin','serpentine'])
def test_tracks_are_closed_and_start_inside(layout):
    world=TrackWorld(SimConfig(layout=layout))
    assert world.length>3
    assert world.evaluation()['off_track_events']==0
    assert np.max(world.lengths)<.1
