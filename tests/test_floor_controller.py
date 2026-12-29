"""Floor-plane controller and its bounded track loss. No hardware."""
from dataclasses import replace
import math

import numpy as np
import pytest

from racecar.control.floor import FloorConfig,FloorController
from racecar.perception.ground import DEFAULT_HORIZON,FOCAL
from racecar.perception.motion import AXLE_BEHIND_CAMERA_CM,CAMERA_HEIGHT_CM
from racecar.perception.vision import RoadObservation

FRAME_NS=40_000_000


def picture(road):
    """Image points of a road given in cm from the rear axle."""
    points=[]
    for x,z in road:
        below=FOCAL*CAMERA_HEIGHT_CM/(z-AXLE_BEHIND_CAMERA_CM)
        points.append((.5+x*below/CAMERA_HEIGHT_CM,DEFAULT_HORIZON+below*16/9))
    return [p for p in points if 0<=p[0]<=1]


STRAIGHT=[(0.,z) for z in np.linspace(13,34,8)]


def seen(road,speed=15.,yaw=0.):
    return RoadObservation(0,'measured',.98,'dark-markings',picture(road),
        evidence={'motion':{'forward_cm':speed*.04,'yaw_rad':yaw,'dt_s':.04,'reliable':True},'horizon':DEFAULT_HORIZON})


def lost(speed=15.,reliable=True):
    return RoadObservation(0,'unknown',.1,'dark-markings',
        evidence={'motion':{'forward_cm':speed*.04,'yaw_rad':0.,'dt_s':.04,'reliable':reliable},'horizon':DEFAULT_HORIZON})


def follow(controller,observations,start=1_000_000_000):
    return [controller.plan(o,start+i*FRAME_NS) for i,o in enumerate(observations)]


def test_offset_and_diagonal_straights_are_not_curves():
    """The old image-space rule asked for a strong turn in both cases."""
    controller=FloorController()
    plans=follow(controller,[seen(STRAIGHT)]*10)
    assert abs(plans[-1].command.steering)<.02
    # 1.5 cm beside the middle on a straight: a gentle correction only. One frame,
    # because a repeated offset without turning would teach a steering error.
    beside=follow(FloorController(),[seen([(1.5,z) for _,z in STRAIGHT])])[-1]
    curve=follow(FloorController(),[seen([(z*z/28,z) for _,z in STRAIGHT])])[-1]
    assert 0<beside.command.steering<.35 and curve.command.steering>.9
    assert plans[-1].command.throttle==1.


def test_curves_steer_to_the_correct_side():
    for sign in (-1,1):
        road=[(sign*z*z/50,z) for _,z in STRAIGHT]
        assert sign*follow(FloorController(),[seen(road)]*5)[-1].command.steering>.3


def test_short_loss_keeps_steering_and_recovers_quickly():
    road=[(z*z/50,z) for _,z in STRAIGHT];controller=FloorController()
    plans=follow(controller,[seen(road,yaw=.6/25)]*25+[lost()]*5+[seen(road,yaw=.6/25)]*4)
    before,during,after=plans[24],plans[25:30],plans[30:]
    throttles=[p.command.throttle for p in [before]+during]
    assert throttles==sorted(throttles,reverse=True) and throttles[-1]>=.5*throttles[0]
    assert all(p.command.steering>0 for p in during)
    assert after[-1].command.throttle==pytest.approx(before.command.throttle)


@pytest.mark.parametrize('speed',[3.,7.,15.,30.])
def test_loss_is_bounded_by_time_and_distance(speed):
    config=FloorConfig();controller=FloorController(config)
    # A road visible far ahead, so that only the loss limits can stop the car.
    road=[(0.,z) for z in np.linspace(13,60,12)]
    follow(controller,[seen(road,speed)]*40)
    plans=follow(controller,[lost(speed)]*40,1_000_000_000+40*FRAME_NS)
    driven=next(i for i,p in enumerate(plans) if p.command.throttle==0)
    assert plans[driven].reason=='track-lost'
    assert driven*.04<=config.loss_time_s+1e-9
    assert driven*.04*speed+speed*config.delay_s<=config.loss_distance_cm+1e-6
    assert all(p.command.throttle==0 for p in plans[driven:])


def test_unmeasured_motion_shortens_the_tolerated_loss():
    road=[(0.,z) for z in np.linspace(13,60,12)]
    def frames(reliable):
        controller=FloorController();follow(controller,[seen(road)]*40)
        plans=follow(controller,[lost(reliable=reliable)]*40,1_000_000_000+40*FRAME_NS)
        return sum(p.command.throttle>0 for p in plans)
    assert 0<frames(False)<frames(True)


def test_no_throttle_before_a_road_was_seen_or_after_a_real_loss():
    controller=FloorController()
    assert all(p.command.throttle==0 for p in follow(controller,[lost(0.)]*5))
    follow(controller,[seen(STRAIGHT)]*10,2_000_000_000)
    assert follow(controller,[lost()]*40,2_400_000_000)[-1].reason=='track-lost'
    weak=replace(seen(STRAIGHT),confidence=.3)
    assert follow(controller,[weak]*3,5_000_000_000)[-1].command.throttle==0
    assert follow(controller,[seen(STRAIGHT)]*3,6_000_000_000)[-1].command.throttle>0


def test_a_run_starts_with_a_ramp_and_never_exceeds_the_limit():
    controller=FloorController(FloorConfig(max_throttle=.6))
    plans=follow(controller,[seen(STRAIGHT,0.)]*20)
    assert plans[0].command.throttle<.15
    assert max(p.command.throttle for p in plans)==pytest.approx(.6)
    controller.forget_commands()
    assert controller.plan(seen(STRAIGHT,0.),3_000_000_000).command.throttle<.15


def test_steering_center_error_is_learned_from_motion():
    """The real car drives straight at a request of about -0.33."""
    controller=FloorController();yaw=0.;offset=0.;requests=[]
    for i in range(150):
        plan=controller.plan(seen([(-offset-z*math.tan(yaw),z) for _,z in STRAIGHT],15.,
                                  .055*(requests[-7]+.33)*.6 if len(requests)>6 else 0.),1_000_000_000+i*FRAME_NS)
        requests.append(plan.command.steering)
        if len(requests)>6: yaw+=.055*(requests[-7]+.33)*.6
        offset+=math.sin(yaw)*.6
    assert controller.steering.straight==pytest.approx(-.33,abs=.12)
    assert abs(offset)<1.5


@pytest.mark.parametrize('bad',[{'loss_distance_cm':30.},{'loss_time_s':2.},{'blind_distance_cm':20.},
                                {'max_throttle':1.2},{'straight_request':.9},{'delay_s':float('nan')}])
def test_limits_cannot_be_configured_away(bad):
    with pytest.raises(ValueError): FloorConfig(**bad)
