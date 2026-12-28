import numpy as np
import pytest

from racecar.control.speed import speed_envelope,stopping_speed


def test_straight_acceleration_envelope_and_short_visibility():
    straight=[[.1,0],[.3,0],[.6,0],[1.,0]]
    fast=speed_envelope(straight)
    short=speed_envelope([[.04,0],[.08,0],[.12,0]])
    assert fast.target_mps==pytest.approx(.8)
    assert short.target_mps<fast.target_mps
    assert short.target_mps*.15+short.target_mps**2/(2*1.2)<=.12-.03+1e-9


def test_upcoming_tight_corner_reduces_speed_before_the_corner():
    curve=[[.05,0],[.10,0],[.15,.01],[.18,.04],[.19,.08],[.19,.13]]
    plan=speed_envelope(curve,max_speed_mps=1.)
    assert plan.curvature_max>5
    assert plan.target_mps<.65
    assert min(plan.profile_mps)<.4


def test_latency_and_confidence_reduce_safe_operating_envelope():
    path=[[.05,0],[.1,0],[.2,0]]
    fresh=speed_envelope(path,latency_s=.05)
    stale=speed_envelope(path,latency_s=.30)
    uncertain=speed_envelope(path,confidence=.6)
    assert stale.target_mps<fresh.target_mps
    assert uncertain.target_mps<fresh.target_mps


def test_stopping_model_matches_physical_distance_equation():
    for distance in [.01,.1,1.]:
        speed=stopping_speed(distance,.8,.12)
        assert speed*.12+speed**2/(2*.8)==pytest.approx(distance)


def test_invalid_speed_inputs_are_rejected():
    with pytest.raises(ValueError): speed_envelope([[.1,0],[.1,0],[.2,0]])
    with pytest.raises(ValueError): speed_envelope([[.1,0],[.2,0],[.3,0]],braking_mps2=0)
    with pytest.raises(ValueError): stopping_speed(np.nan,1,.1)
