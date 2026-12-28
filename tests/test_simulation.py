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


def test_benchmark_metrics_are_json_serializable():
    import importlib.util
    import json
    from pathlib import Path
    path=Path(__file__).resolve().parents[1]/'scripts/benchmark_simulation.py'
    spec=importlib.util.spec_from_file_location('benchmark',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    report,_,_=module.trial(SimConfig(width=320,height=180),duration=.15)
    json.dumps(report)
    assert report['performance']['human_interventions']==0
    assert report['configuration']['camera_delay']==.05


@pytest.mark.parametrize('style',['white','pink','dark'])
def test_visual_stress_changes_appearance_without_changing_navigation_geometry(style):
    plain=TrackWorld(SimConfig(style=style))
    stress=TrackWorld(SimConfig(style=style,stress=True))
    np.testing.assert_array_equal(plain.path,stress.path)
    assert not np.array_equal(plain.texture,stress.texture)
    assert not np.array_equal(plain.camera(),stress.camera())
