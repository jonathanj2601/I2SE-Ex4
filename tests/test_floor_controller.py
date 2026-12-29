"""Floor-plane controller and its bounded track loss. No hardware."""
from dataclasses import replace
import math

import numpy as np
import pytest

from racecar.control.floor import FloorConfig,FloorController,steering_range,target_speeds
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


def centered(**changes):
    """A car that drives straight at the center byte and can turn at 16 cm to the right."""
    return FloorController(FloorConfig(**{**dict(straight_bytes=0.,left_bytes=32.,right_bytes=74.),**changes}))


def test_offset_and_diagonal_straights_are_not_curves():
    """The old image-space rule asked for a strong turn in both cases."""
    controller=centered();plans=follow(controller,[seen(STRAIGHT)]*10)
    assert abs(plans[-1].command.steering)<.02
    # 1.5 cm beside the middle on a straight: a gentle correction only. One frame,
    # because a repeated offset without turning would teach a steering error.
    beside=follow(centered(),[seen([(1.5,z) for _,z in STRAIGHT])])[-1]
    curve=follow(centered(),[seen([(z*z/28,z) for _,z in STRAIGHT])])[-1]
    assert 0<beside.command.steering<.45 and curve.command.steering>.9
    assert plans[-1].command.throttle>.8


def test_curves_steer_to_the_correct_side():
    for sign in (-1,1):
        road=[(sign*z*z/50,z) for _,z in STRAIGHT]
        assert sign*follow(centered(),[seen(road)]*5)[-1].command.steering>.3


def corner(radius,begins):
    """A straight that becomes a right-hand arc."""
    arc=np.linspace(13,34,12);road=[]
    for along in arc:
        angle=max(0.,along-begins)/radius
        road.append((radius*(1-math.cos(angle)),min(along,begins)+radius*math.sin(angle)))
    return road


def test_a_car_with_a_wide_turning_circle_turns_in_earlier():
    """Runs 20261229: following the dashes until the bend starts ends up wide."""
    road=np.array(corner(14.,10.))
    wide=centered(right_bytes=41.)._choose(road,5.6)[0]
    tight=centered(right_bytes=90.)._choose(road,5.6)[0]
    assert wide>.015 and wide>1.5*tight


def test_a_curve_within_reach_is_not_cut():
    """The gentle left curve of Track 1 (about 55 cm) needs no shortcut."""
    z=np.linspace(6,34,15);road=np.column_stack((-(55-np.sqrt(55**2-z**2)),z))
    assert centered()._choose(road,5.6)[0]==pytest.approx(-1/55,abs=.006)


def test_each_side_uses_its_own_verified_range():
    from racecar.control.floor import SteeringModel
    from racecar.hardware.transport import ActuatorCalibration
    wire=ActuatorCalibration(steering_left=88,steering_center=118,steering_right=192,throttle_forward=144,
                             steering_limit=1.,throttle_limit=1.)
    model=SteeringModel(FloorConfig(**steering_range(wire,118)))
    assert model.request(0.)==0. and model.request(.2)==1. and model.request(-.2)==-1.
    for byte in (100,150,180):
        request=model.request(.00084*(byte-118))
        command=follow(FloorController(),[seen(STRAIGHT)])[0].command
        assert wire.encode(replace(command,steering=request,throttle=0.))[9]==byte
    # A mirrored car has its right side at the low bytes.
    mirrored=ActuatorCalibration(steering_left=192,steering_center=128,steering_right=64)
    assert steering_range(mirrored,119)['straight_bytes']==9


TURN=[(z*z/45,z) for _,z in STRAIGHT]


FAST=dict(throttle_span=60.,curve_cms=23.)  # Profile limit 192.
GENTLE=[(z*z/90,z) for _,z in STRAIGHT]  # A real curve, driven at the curve speed.


def drive(controller,road,seconds,plant,speed=0.,reliable=True,start=1_000_000_000):
    """A car whose speed follows the delayed throttle; returns (speed, throttle byte)."""
    history=[];sent=[0.]*9
    for i in range(round(seconds/.04)):
        speed+=(plant(sent[-9])-speed)*.04/.6
        o=seen(road,speed);o.evidence['motion']['reliable']=reliable(i*.04) if callable(reliable) else reliable
        p=controller.plan(o,start+i*FRAME_NS)
        sent.append(4+60*p.command.throttle if p.command.throttle else 0.);history.append((speed,128+sent[-1],p))
    return history


def pulse(controller,road,seconds,mean,swing=8.,**options):
    """The real car: its speed swings twice a second whatever the throttle does."""
    sent=[];start=options.get('start',1_000_000_000)
    for i in range(round(seconds/.04)):
        p=controller.plan(seen(road,max(0.,mean+swing*np.sin(i*.04*4*np.pi))),start+i*FRAME_NS)
        sent.append(128+(4+controller.config.throttle_span*p.command.throttle if p.command.throttle else 0.))
    return np.array(sent)


@pytest.mark.parametrize('span,curve',[(12.,12.5),(20.,14.6),(28.,16.7),(60.,23.)])
def test_the_throttle_in_a_turn_is_steady_although_the_speed_pulses(span,curve):
    # Run 20261229_182946: it followed the pulse, went to neutral and the car stood still.
    controller=centered(throttle_span=span,curve_cms=curve);sent=pulse(controller,TURN,6.,curve)[40:]
    assert np.ptp(sent)<=1.5 and sent.min()>=142 and sent.max()<=132+span
    assert sent.mean()==pytest.approx(128+controller.hold.byte(curve),abs=controller.hold.LARGEST+.1)


def test_one_smooth_reduction_leads_from_the_straight_into_a_turn():
    controller=centered(throttle_span=20.,curve_cms=14.6);road=[(0.,z) for z in np.linspace(13,60,16)]
    before=pulse(controller,road,3.,18.);after=pulse(controller,TURN,3.,16.,start=4_000_000_000)
    assert before[-1]==152 and after[-1]>=142 and np.abs(np.diff(np.r_[before[-1],after])).max()<=.81
    lowest=int(np.argmin(after));assert np.diff(after[:lowest+1]).max()<=.15 and after[lowest:].max()-after.min()<=1.


def test_a_car_too_fast_or_too_slow_for_a_turn_is_corrected_slowly():
    fast,slow=(pulse(centered(throttle_span=20.,curve_cms=14.6),TURN,6.,mean,2.) for mean in (30.,3.))
    assert 142<=fast[-1]<146 and slow[-1]==152 and max(np.abs(np.diff(v[20:])).max() for v in (fast,slow))<=.81


def test_a_clear_straight_gets_the_whole_limit_and_a_curve_ahead_brakes_in_time():
    # Run 20261229_180320 held the car back on the straight at 75-90% of the limit.
    road=[(0.,z) for z in np.linspace(13,60,16)]
    controller=FloorController(FloorConfig(straight_bytes=0.));history=drive(controller,road,3.,lambda b:max(0,b-6)*1.35/5)
    assert all(p.command.throttle==1. for _,_,p in history[25:])
    # At every distance the car can still slow down to the curve speed, with 3 cm to spare.
    config=controller.config
    for clear in (0.,3.,10.,30.,60.):
        speed=controller.hold.target(clear);assert speed>=config.curve_cms
        assert (speed**2-config.curve_cms**2)/(2*config.brake_cms2)<=max(0.,clear-3)+1e-6
    # The clear distance ends at the curve, from the nose of the car, and never past the last dash.
    bent=np.array([(0. if z<40 else (z-40)**2/40,z) for z in np.linspace(13,60,24)])
    assert controller._clear(np.array(road))==pytest.approx(60-6.5,abs=.1) and 15<controller._clear(bent)<=40-6.5


def test_one_badly_placed_dash_does_not_brake_the_car():
    road=[(0.,z) for z in np.linspace(13,60,16)];bad=[(1.5 if i==4 else 0.,z) for i,(_,z) in enumerate(road)]
    controller=FloorController(FloorConfig(straight_bytes=0.));follow(controller,[seen(road,12.)]*25)
    assert follow(controller,[seen(bad,12.)],1_000_000_000+25*FRAME_NS)[0].command.throttle==1.


def test_an_unmeasured_speed_never_raises_the_throttle():
    controller=centered(**FAST)
    history=drive(controller,STRAIGHT,4.,lambda b:10.,reliable=lambda t:t<1.)
    before=history[24][1];blind=[b for _,b,_ in history[25:]]
    assert before>144 and max(blind)<=before+.1 and max(blind[10:])<=144.01


def test_a_stalled_car_gets_the_limit_and_then_neutral_for_good():
    controller=centered();plans=[p for _,_,p in drive(controller,STRAIGHT,5.,lambda b:0.)]
    stopped=next(i for i,p in enumerate(plans) if p.reason=='stalled')
    assert 2.5<=stopped*.04<4.5 and all(p.command.throttle==0 for p in plans[stopped:])
    assert max(p.command.throttle for p in plans)<=1.


def test_only_the_approved_target_speeds_exist():
    assert target_speeds({})=={'cruise_cms':26.,'curve_cms':18.}
    assert target_speeds({'target_speed_cms':[28,20]})=={'cruise_cms':28.,'curve_cms':20.}
    with pytest.raises(ValueError): target_speeds({'target_speed_cms':[40,30]})


def swing(speed,delay,seconds=8.,noise=.25,seed=1):
    """Wheel bytes and offsets on a long straight, with the car's real delay and packets."""
    rng=np.random.default_rng(seed);controller=FloorController(FloorConfig(left_bytes=39.,right_bytes=81.,straight_bytes=0.,throttle_span=20.))
    sent=[];wheel=0.;x=-1.2;yaw=.15;out=[];moved=(0.,0.)
    for i in range(round(seconds/.04)):
        road=[((-x+rng.normal(0,noise)*z/20)/math.cos(yaw)-math.tan(yaw)*z,z) for z in np.linspace(11+i%5,46,9)]
        picture_=RoadObservation(0,'measured',.98,'dark-markings',picture(road),evidence={'horizon':DEFAULT_HORIZON,
            'motion':{'forward_cm':moved[0],'yaw_rad':moved[1]+rng.normal(0,.0015),'dt_s':.04,'reliable':True}})
        steering=controller.plan(picture_,1_000_000_000+i*FRAME_NS).command.steering
        sent.append(steering*(81 if steering>0 else 39));due=sent[max(0,i-round(delay/.04))] if i*.04>=delay else 0.
        wheel+=(due-wheel)*.6;forward=speed*(1+.35*math.sin(i*.04*4*math.pi))*.04;turn=.00086*wheel*forward
        x+=forward*math.sin(yaw+turn/2);yaw+=turn;moved=(forward,turn);out.append((sent[-1],x))
    return np.array(out)


@pytest.mark.parametrize('speed',[26.,34.])
@pytest.mark.parametrize('delay',[.20,.28,.32])
def test_steering_does_not_swing_at_speed_whatever_the_exact_delay(speed,delay):
    # Run 20261229_185433: from end to end every .8 s, because a wrong delay taught half the real gain.
    for seed in (1,2):
        out=swing(speed,delay,seed=seed);late=out[75:]
        assert np.ptp(late[:,0])<40 and np.abs(late[:,1]).max()<2.5
        assert np.ptp(out[-50:,0])<=np.ptp(out[25:75,0])+15


def test_the_learned_gain_stays_near_the_measured_one():
    model=FloorController().steering
    for _ in range(300): model.observe(.5,1.,.0001)
    assert model.gain>=.9*FloorConfig.curvature_per_byte


def test_a_left_and_a_right_turn_after_each_other_are_no_straight():
    # Before the last turn of Track 1 their sum was near zero, and the car turned in late.
    z=np.linspace(6,40,18);bent=np.column_stack((-1.5*np.sin((z-6)/34*2*np.pi),z));straight=np.column_stack((0*z,z))
    controller=centered();assert controller._calm(straight)==1. and abs(controller._ahead(bent)[0])<.1 and controller._calm(bent)<.9


def test_the_car_turns_with_a_tight_turn_to_keep_its_dashes_in_view():
    # In the last turn of Track 1 the car stayed in the lane but the dashes left the picture.
    road=np.array(corner(14.,6.))
    free,looking=(centered(right_bytes=81.,view_weight=w)._choose(road,5.6)[0] for w in (0.,10.))
    assert looking>1.4*free>0


def test_no_hard_swing_away_from_a_turn_in_view():
    road=[(0. if z<26 else (z-26)**2/24,z) for z in np.linspace(13,48,12)]
    for sign in (-1,1):
        controller=centered(right_bytes=81.,left_bytes=81.);plans=follow(controller,[seen([(sign*x,z) for x,z in road],26.)]*15)
        assert min(sign*p.command.steering for p in plans)>-.45


def test_a_visible_curve_slows_the_car_before_it_arrives():
    controller=centered(**FAST);far=[(0. if z<20 else (z-20)**2/30,z) for _,z in STRAIGHT]
    plain=follow(centered(**FAST),[seen(STRAIGHT)]*3)[-1];early=follow(controller,[seen(far)]*3)[-1]
    assert early.target_speed_mps<plain.target_speed_mps-.015


def test_a_short_loss_in_a_turn_lowers_the_throttle_gradually():
    controller=centered(throttle_span=20.,curve_cms=14.6);pulse(controller,TURN,3.,14.)
    sent=[132+20*p.command.throttle for p in follow(controller,[lost(8.)]*12,4_000_000_000)]
    assert sent==sorted(sent,reverse=True) and sent[4]>142 and sent[-1]>=138


def test_short_loss_keeps_steering_and_recovers_quickly():
    road=[(z*z/50,z) for _,z in STRAIGHT];controller=FloorController()
    plans=follow(controller,[seen(road,yaw=.6/25)]*25+[lost()]*5+[seen(road,yaw=.6/25)]*4)
    before,during,after=plans[24],plans[25:30],plans[30:]
    throttles=[p.command.throttle for p in [before]+during]
    assert throttles==sorted(throttles,reverse=True) and throttles[-1]>=.5*throttles[0]
    assert all(p.command.steering>0 for p in during)
    assert after[-1].command.throttle==pytest.approx(before.command.throttle,abs=.05)


@pytest.mark.parametrize('speed',[3.,7.,15.,30.])
def test_loss_is_bounded_by_time_and_distance(speed):
    config=FloorConfig();controller=FloorController(config)
    # A road visible far ahead, so that only the loss limits can stop the car.
    road=[(0.,z) for z in np.linspace(13,60,12)]
    follow(controller,[seen(road,speed)]*40)
    plans=follow(controller,[lost(speed)]*40,1_000_000_000+40*FRAME_NS)
    driven=next(i for i,p in enumerate(plans) if p.reason=='track-lost')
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
    """The car really drives straight 14 bytes left of the center, not 9."""
    controller=FloorController();yaw=0.;offset=0.;requests=[]
    for i in range(200):
        turn=.00084*32*(requests[-9]+14/32)*.6 if len(requests)>8 else 0.
        plan=controller.plan(seen([(-offset-z*math.tan(yaw),z) for _,z in STRAIGHT],15.,turn),1_000_000_000+i*FRAME_NS)
        requests.append(plan.command.steering);yaw+=turn;offset+=math.sin(yaw)*.6
    assert controller.steering.straight==pytest.approx(-14,abs=3)
    assert abs(offset)<1.5


@pytest.mark.parametrize('bad',[{'loss_distance_cm':30.},{'loss_time_s':2.},{'blind_distance_cm':20.},
                                {'max_throttle':1.2},{'straight_bytes':40.},{'delay_s':float('nan')}])
def test_limits_cannot_be_configured_away(bad):
    with pytest.raises(ValueError): FloorConfig(**bad)
