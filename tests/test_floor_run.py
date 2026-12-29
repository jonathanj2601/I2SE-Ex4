"""Journal-only tests: no socket is ever constructed here."""
import json
from pathlib import Path
import time

import pytest

import racecar.hardware.floor_run as floor_run
from racecar.hardware.floor_run import FloorPlan,normalized,run_floor
from racecar.hardware.transport import ActuatorCalibration
from racecar.models import DriveCommand

CAR=ActuatorCalibration(96,128,160,128,144,1.,1.,0,4)


@pytest.fixture(autouse=True)
def no_network(monkeypatch):
    def refuse(*_,**__): raise AssertionError('network access attempted')
    monkeypatch.setattr('socket.socket',refuse)


def entries(path): return [json.loads(line) for line in Path(path).read_text().splitlines()]


@pytest.mark.parametrize('bad',[{'wheel':95},{'wheel':161},{'throttle':145},{'throttle':127},{'seconds':4.1},{'seconds':0.}])
def test_plan_cannot_leave_the_verified_ranges(bad):
    with pytest.raises(ValueError): FloorPlan(**bad)


def test_every_allowed_byte_is_encoded_exactly():
    for wheel in range(96,161):
        for throttle in (128,132,136,140,143,144):
            s,t=normalized(FloorPlan(wheel,throttle),CAR);packet=CAR.encode(DriveCommand(s,t,0,1))
            assert (packet[9],packet[10])==(wheel,throttle)


def test_profile_limits_are_not_bypassed():
    limited=ActuatorCalibration(96,128,160,128,144,.5,.5,0,4)
    for plan in (FloorPlan(96,136),FloorPlan(128,144)):
        with pytest.raises(ValueError): normalized(plan,limited)


def test_physical_run_needs_acknowledgements_and_verified_profile(tmp_path):
    with pytest.raises(PermissionError): run_floor(FloorPlan(),tmp_path/'r.json',profile=tmp_path/'none.json')
    profile=tmp_path/'p.json';profile.write_text(json.dumps({'camera_verified':True}))
    with pytest.raises(PermissionError):
        run_floor(FloorPlan(),tmp_path/'r.json',profile=profile,floor_ack=floor_run.FLOOR_ACK,arm_ack='ARM REAL CAR')
    assert not (tmp_path/'r.json').exists()


def test_run_settles_steering_then_drives_for_the_time_and_ends_neutral(tmp_path):
    log=tmp_path/'j.jsonl'
    result=run_floor(FloorPlan(96,144,.6),tmp_path/'r.json',calibration=CAR,journal=log)
    rows=entries(log);drive=[r for r in rows if r['throttle']>0]
    assert result['outcome']=='completed' and result['physical_result_verified'] is False
    assert {r['steering'] for r in drive}=={-1.} and {r['throttle'] for r in drive}=={1.}
    assert any(r['steering']==-1. and r['throttle']==0 for r in rows[:rows.index(drive[0])])
    assert .4<(drive[-1]['sent_ns']-drive[0]['sent_ns'])/1e9<.75
    assert rows[-1]['throttle']==0 and rows[-1]['steering']==0


def test_operator_key_stops_early(tmp_path):
    log=tmp_path/'j.jsonl';begin=[]
    def key():
        begin.append(time.monotonic());return begin[-1]-begin[0]>.6
    result=run_floor(FloorPlan(128,140,3.),tmp_path/'r.json',calibration=CAR,journal=log,stop_requested=key)
    rows=entries(log)
    assert result['outcome']=='operator-stop' and result['motor_command_s']<1.
    assert rows[-1]['throttle']==0


def test_hung_operator_loop_is_stopped_by_the_supervisor(tmp_path):
    log=tmp_path/'j.jsonl';calls=[]
    def hang():
        calls.append(1)
        if len(calls)==30: time.sleep(1.)
        return False
    result=run_floor(FloorPlan(128,140,2.),tmp_path/'r.json',calibration=CAR,journal=log,stop_requested=hang)
    drive=[r for r in entries(log) if r['throttle']>0]
    assert result['outcome'].startswith('fault') and entries(log)[-1]['throttle']==0
    assert (drive[-1]['sent_ns']-drive[0]['sent_ns'])/1e9<.8


HIGH=ActuatorCalibration(96,128,160,128,144,1.,1.,0,4)


@pytest.mark.parametrize('bad',[{'throttle':152},{'throttle':150,'above_144':True},{'throttle':164,'above_144':True},
                                {'throttle':144,'above_144':True},{'throttle':152,'above_144':True,'seconds':1.1}])
def test_steps_above_144_are_explicit_single_and_short(bad):
    with pytest.raises(ValueError): FloorPlan(**bad)


def test_each_high_step_needs_its_own_stop_check_and_the_previous_step(tmp_path):
    def drive(byte): return run_floor(FloorPlan(128,byte,.2,True),tmp_path/f'z{byte}.json',calibration=HIGH,journal=tmp_path/'j.jsonl')
    def check(byte,saw):
        report=tmp_path/f'raised{byte}.json'
        result=run_floor(FloorPlan(128,byte,.4,True),report,calibration=HIGH,journal=tmp_path/'j.jsonl',raised_stop_check=True)
        assert result['outcome']=='automatic-stop' and result['motor_command_s']<.35
        return floor_run.confirm_raised_stop(report,saw)
    with pytest.raises(PermissionError,match='STOP check'): drive(152)
    assert not check(152,False)
    with pytest.raises(PermissionError,match='STOP check'): drive(152)
    assert check(152,True)
    assert check(160,True)
    with pytest.raises(PermissionError,match='previous step 152'): drive(160)
    assert drive(152)['outcome']=='completed'
    assert drive(160)['outcome']=='completed'
    assert entries(tmp_path/'j.jsonl')[-1]['throttle']==0


def test_old_stop_checks_do_not_count(tmp_path):
    (tmp_path/'raised.json').write_text(json.dumps({'raised_stop_check':True,'operator_saw_stop':True,
        'plan':{'throttle':152},'finished_unix_s':time.time()-floor_run.CHECK_VALID_S-1}))
    assert floor_run.missing_step_evidence(FloorPlan(128,152,1.,True),tmp_path)


def test_steps_above_160_only_turn_raised_wheels(tmp_path):
    for byte in (168,176,184,192):
        assert 'no blind floor run' in floor_run.missing_step_evidence(FloorPlan(128,byte,1.,True),tmp_path)
    result=run_floor(FloorPlan(128,192,.4,True),tmp_path/'r.json',calibration=HIGH,journal=tmp_path/'j',raised_stop_check=True)
    assert result['outcome']=='automatic-stop'


def test_supervisor_refuses_a_high_step_for_ordinary_driving(tmp_path):
    from racecar.hardware.process import ActuatorProcess
    for options in ({'floor_step':152},{'floor_step':152,'race_duration_s':60},{'floor_step':170,'race_duration_s':1.},
                    {'floor_step':146,'race_duration_s':1.}):
        with pytest.raises(ValueError): ActuatorProcess(journal=tmp_path/'j',**options)


def test_high_step_byte_is_exact():
    from dataclasses import replace
    for byte in (152,160,168,176,184,192):
        calibration=replace(HIGH,throttle_forward=byte)
        s,t=normalized(FloorPlan(118,byte,1.,True),calibration);packet=calibration.encode(DriveCommand(s,t,0,1))
        assert (packet[9],packet[10])==(118,byte)
