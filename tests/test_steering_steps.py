"""Steering range, wide floor runs and the v2 profile. Journals and files only."""
from dataclasses import replace
import json
import time

import pytest

from racecar.hardware import floor_run,profile_v2
from racecar.hardware.floor_run import FloorPlan,run_floor
from racecar.hardware.probe import STEERING_STEPS,ProbePlan,run_probe
from racecar.hardware.process import ActuatorProcess
from racecar.hardware.steering_steps import allowed,step_side,verified_limit
from racecar.hardware.transport import ActuatorCalibration,load_verified_profile

CAR=ActuatorCalibration(96,128,160,128,144,1.,1.,0,4)


@pytest.fixture(autouse=True)
def no_network(monkeypatch):
    def refuse(*_,**__): raise AssertionError('network access attempted')
    monkeypatch.setattr('socket.socket',refuse)


@pytest.mark.parametrize('bad',[dict(wheel=184,previous_wheel=160),dict(wheel=216,previous_wheel=208),dict(wheel=56,previous_wheel=64),
                                dict(wheel=168,previous_wheel=160,throttle=140),dict(wheel=168,previous_wheel=160,duration_s=.9),
                                dict(wheel=200),dict(wheel=160,previous_wheel=168)])
def test_steering_steps_are_single_neutral_and_short(bad):
    with pytest.raises(ValueError): ProbePlan(**bad)


def test_a_step_shows_the_previous_byte_then_the_new_one_and_ends_neutral(tmp_path):
    result=run_probe(ProbePlan(168,128,.2,0.,160),tmp_path/'r.json',journal=tmp_path/'j')
    packets=[bytes.fromhex(json.loads(line)['packet']) for line in (tmp_path/'j').read_text().splitlines()]
    wheels=[p[9] for p in packets]
    assert result['error'] is None and {p[10] for p in packets}=={128}
    assert list(dict.fromkeys(wheels))==[128,160,168] and wheels[-1]==128


def side(folder,answers,name='1',which='right'):
    replies=iter(answers);sent=[]
    result=step_side(which,folder/f'{name}_{which}.json',confirm=lambda b:True,observe=lambda b:next(replies),
                     probe=lambda plan:sent.append(plan.wheel) or {'error':None})
    return result,sent


@pytest.mark.parametrize('answers,limit,ended',[(['FARTHER','FARTHER','SAME'],176,'no-extra-angle'),
    (['PROBLEM'],160,'buzzing-strain-or-heat'),(['FARTHER','?'],168,'buzzing-strain-or-heat'),
    (['FARTHER']*6,208,'all-steps-turned-farther')])
def test_the_step_before_the_first_doubt_is_the_limit(tmp_path,answers,limit,ended):
    result,sent=side(tmp_path,answers)
    assert (result['verified_limit'],result['ended'])==(limit,ended) and len(sent)==len(answers)
    assert verified_limit(tmp_path,'right')==limit and verified_limit(tmp_path,'left')==96
    assert allowed(tmp_path,limit) and not any(allowed(tmp_path,b) for b in STEERING_STEPS['right'] if b>limit)


def test_wide_floor_runs_need_opt_in_and_the_raised_check(tmp_path):
    with pytest.raises(ValueError): FloorPlan(176)
    for byte in (170,216,56,160): 
        with pytest.raises(ValueError): FloorPlan(byte,wide_steering=True)
    plan=FloorPlan(176,144,.2,wide_steering=True);folder=tmp_path/'floor_runs'
    drive=lambda p:run_floor(p,folder/'r.json',calibration=CAR,journal=tmp_path/'j')
    with pytest.raises(PermissionError,match='raised wheels'): drive(plan)
    side(tmp_path/'steering_steps',['FARTHER','FARTHER','SAME'])
    assert drive(plan)['outcome']=='completed'
    with pytest.raises(PermissionError,match='raised wheels'): drive(replace(plan,wheel=184))
    with pytest.raises(ValueError): run_floor(plan,folder/'x.json',calibration=CAR,journal=tmp_path/'j',raised_stop_check=True)
    packet=floor_run.opened(plan,CAR);s,t=floor_run.normalized(plan,packet)
    assert (s,t)==(1.,1.) and packet.steering_right==176 and packet.steering_left==96


def test_the_supervisor_refuses_wide_steering_for_ordinary_driving(tmp_path):
    for options in ({'steering_step':176},{'steering_step':170,'race_duration_s':1.},{'steering_step':216,'race_duration_s':1.}):
        with pytest.raises(ValueError): ActuatorProcess(journal=tmp_path/'j',**options)


def measured(byte,slope=.00085,straight=118):
    curvature=slope*(byte-straight);turning=abs(curvature)>1/150
    return {'wheel':byte,'throttle':144,'distance_cm':35.,'direction':('right' if curvature>0 else 'left') if turning else 'straight',
            'radius_cm':1/abs(curvature) if turning else None,'radius_reliable':turning}


ORIGINAL={**{k:True for k in ('camera_verified','neutral_verified','steering_verified','throttle_verified',
          'emergency_stop_verified','watchdog_verified','orientation_verified')},'verification_evidence':{'steering_verified':{}},
          'control_endpoint':{'host':'192.168.0.9','port':23458},'race_throttle_limit':1.,
          'actuator_calibration':dict(steering_left=96,steering_center=128,steering_right=160,throttle_neutral=128,throttle_forward=144,
                                      steering_limit=1.,throttle_limit=1.,steering_deadband=0,throttle_deadband=4)}


def test_v2_is_built_from_the_raised_steps_alone(tmp_path):
    side(tmp_path,['FARTHER']*4+['SAME']);side(tmp_path,['FARTHER','FARTHER','SAME'],which='left')
    profile=profile_v2.build(ORIGINAL,tmp_path);path=tmp_path/'v2.json';profile_v2.save(profile,path)
    c=load_verified_profile(path)[1];assert (c.steering_left,c.steering_center,c.steering_right,c.throttle_forward)==(80,119,192,144)
    assert profile['steering_response']=={'straight_byte':119,'curvature_per_byte':.00084}


def test_v2_uses_only_verified_and_measured_bytes(tmp_path):
    side(tmp_path,['FARTHER']*3+['SAME']);side(tmp_path,['FARTHER','SAME'],which='left')  # Right 184, left 88.
    before=json.dumps(ORIGINAL)
    runs=[measured(b) for b in (118,96,88,80,160,176,184,192)]
    profile=profile_v2.build(ORIGINAL,tmp_path,runs);actuator=profile['actuator_calibration']
    assert (actuator['steering_left'],actuator['steering_center'],actuator['steering_right'],actuator['throttle_forward'])==(88,118,184,144)
    assert profile['steering_response']['curvature_per_byte']==pytest.approx(.00085,rel=.03) and json.dumps(ORIGINAL)==before
    path=tmp_path/'v2.json';path.write_text(json.dumps(profile));load_verified_profile(path)
    # A byte that does not turn tighter on the floor is not used.
    stuck=[m if m['wheel']<184 else {**m,'radius_cm':1/(.00085*58)} for m in runs]
    assert profile_v2.build(ORIGINAL,tmp_path,stuck)['actuator_calibration']['steering_right']==176
    with pytest.raises(ValueError,match='Not enough'): profile_v2.build(ORIGINAL,tmp_path,runs[:2])
    with pytest.raises(ValueError,match='contradict'): profile_v2.build(ORIGINAL,tmp_path,[measured(b,.003) for b in (118,96,160,150)])


@pytest.mark.parametrize('change',[{'steering_right':184},{'steering_left':88},{'throttle_forward':152},{'throttle_forward':192},{'throttle_forward':200}])
def test_wider_ranges_without_measurements_are_refused(tmp_path,change):
    path=tmp_path/'p.json';path.write_text(json.dumps({**ORIGINAL,'actuator_calibration':{**ORIGINAL['actuator_calibration'],**change}}))
    with pytest.raises(PermissionError): load_verified_profile(path)


def test_throttle_limit_rises_one_step_after_a_clean_lap_and_a_stop_check(tmp_path,monkeypatch):
    profile=profile_v2.build(ORIGINAL,tmp_path);session=tmp_path/'s'
    good=dict(mode='physical-race',error=None,throttle_limit=144,laps=1);run=dict(good)
    monkeypatch.setattr(profile_v2,'analyze',lambda _:run)
    def stop_check(byte,seen=True,age=0):
        (tmp_path/f'a{byte}.json').write_text(json.dumps({'raised_stop_check':True,'operator_saw_stop':seen,'plan':{'throttle':byte},'finished_unix_s':time.time()-age}))
    step=lambda byte,s=session:profile_v2.change_throttle(profile,byte,tmp_path,s)
    with pytest.raises(ValueError): step(160)
    for options in (dict(seen=False),dict(age=25*3600)):
        stop_check(152,**options)
        with pytest.raises(PermissionError,match='STOP check'): step(152)
    stop_check(152)
    with pytest.raises(PermissionError,match='clean lap'): step(152,None)
    for change,text in (({'error':'lost'},'fault'),({'throttle_limit':140},'not 144'),({'laps':0},'full lap'),({'mode':'camera-preview'},'physical')):
        run.clear();run.update(good|change)
        with pytest.raises(PermissionError,match=text): step(152)
    # 152 and not beyond; from there only the target speed rises, one step at a time.
    run.clear();run.update(good);stop_check(152)
    with pytest.raises(PermissionError,match='only at throttle'): profile_v2.change_speed(profile,(28,20),session)
    profile=step(152);path=tmp_path/'v2.json';profile_v2.save(profile,path);assert load_verified_profile(path)[1].throttle_forward==152
    for byte in (160,192,200):
        with pytest.raises(ValueError): step(byte)
    with pytest.raises(PermissionError,match='144, not 152'): profile_v2.change_speed(profile,(28,20),session)
    run.update(throttle_limit=152)
    with pytest.raises(PermissionError,match='one step'): profile_v2.change_speed(profile,(29,21),session)
    with pytest.raises(ValueError): profile_v2.change_speed(profile,(40,30),session)
    faster=profile_v2.change_speed(profile,(28,20),session);assert faster['target_speed_cms']==[28,20]
    assert profile_v2.change_speed(faster,(26,18))['target_speed_cms']==[26,18]
    assert profile_v2.change_throttle(profile,144,tmp_path)['actuator_calibration']['throttle_forward']==144
