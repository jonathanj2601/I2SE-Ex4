import json
import multiprocessing as mp
import os
import time

import pytest

from racecar.hardware.process import ActuatorProcess
from racecar.hardware.transport import ActuatorCalibration,CalibratedActuator,UdpTransport,load_verified_profile
from racecar.models import DriveCommand


def wait_state(process,expected,timeout=3):
    deadline=time.monotonic()+timeout
    while time.monotonic()<deadline:
        state=process.snapshot()
        if state['state']==expected: return state
        time.sleep(.01)
    raise AssertionError(process.snapshot())


def journal(path):
    return [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]


def test_transport_authorization_precedes_socket_creation_and_mapping_is_proportional():
    calls=[]
    class FakeSocket:
        def settimeout(self,value): pass
        def sendto(self,data,address): calls.append((data,address));return len(data)
        def close(self): pass
    def factory(*_): calls.append('opened');return FakeSocket()
    with pytest.raises(PermissionError): UdpTransport(('172.16.11.1',23458),socket_factory=factory)
    assert calls==[]
    transport=UdpTransport(('172.16.11.1',23458),authorized=True,operator_present=True,socket_factory=factory)
    actuator=CalibratedActuator(transport,ActuatorCalibration(steering_limit=.5,throttle_limit=.15),clock=lambda:100)
    actuator.apply(DriveCommand(1,1,100,200))
    packet=calls[-1][0]
    assert packet[9]==160 and packet[10]==138 and packet[14]==160^138^128
    with pytest.raises(TimeoutError): actuator.apply(DriveCommand(0,.1,1,2))
    actuator.close()


def test_unverified_physical_profile_cannot_start_a_process(tmp_path):
    path=tmp_path/'hardware.json';path.write_text(json.dumps({'camera_verified':True}))
    with pytest.raises(PermissionError): load_verified_profile(path)
    with pytest.raises(PermissionError): ActuatorProcess(profile=path)
    with pytest.raises(PermissionError): ActuatorProcess(profile=path,authorized=True,
                    operator_present=True,arm_ack='ARM REAL CAR')


def test_independent_process_expires_commands_while_producer_is_idle(tmp_path):
    path=tmp_path/'actuator.jsonl'
    process=ActuatorProcess(journal=path)
    try:
        process.start();process.arm(operator_confirmed=True)
        wait_state(process,'armed')
        now=time.monotonic_ns()
        process.submit(DriveCommand(.1,.2,now,now+250_000_000),now)
        wait_state(process,'running')
        state=wait_state(process,'fault')
        assert state['reason'] in {'missing-or-expired-command','stale-frame'}
        entries=journal(path)
        assert any(e['throttle']==.2 for e in entries)
        assert entries[-1]['throttle']==0
        process.submit(DriveCommand(.1,.2,time.monotonic_ns(),time.monotonic_ns()+100_000_000),time.monotonic_ns())
        time.sleep(.08)
        assert process.snapshot()['state']=='fault'
    finally: process.close()


def abandoned_producer(path):
    process=ActuatorProcess(journal=path)
    process.start();process.arm(operator_confirmed=True)
    wait_state(process,'armed')
    now=time.monotonic_ns()
    process.submit(DriveCommand(0,.2,now,now+1_000_000_000),now)
    wait_state(process,'running')
    os._exit(0)


def test_supervisor_observes_parent_process_death(tmp_path):
    path=tmp_path/'orphan.jsonl'
    producer=mp.get_context('spawn').Process(target=abandoned_producer,args=(str(path),))
    producer.start();producer.join(12)
    try:
        assert producer.exitcode==0
        deadline=time.monotonic()+4
        while time.monotonic()<deadline:
            if path.exists():
                entries=journal(path)
                if entries and entries[-1]['throttle']==0: break
            time.sleep(.03)
        assert any(e['throttle']>.1 for e in entries)
        assert entries[-1]['throttle']==0
    finally:
        if producer.is_alive(): producer.terminate();producer.join(2)


def test_replacement_throttle_mapping_and_last_successful_send_are_explicit():
    class FakeTransport:
        fail=False
        def send(self,packet):
            if self.fail: raise OSError('injected local send error')
    calibration=ActuatorCalibration(steering_left=96,steering_right=160,
        throttle_forward=136,steering_limit=1,throttle_limit=1,throttle_deadband=4)
    transport=FakeTransport();actuator=CalibratedActuator(transport,calibration,clock=lambda:100)
    for request,expected in [(0,128),(.07,132),(.15,133),(.35,133),(.5,134),(.7,135),(1,136)]:
        actuator.apply(DriveCommand(0,request,100,200))
        assert actuator.last_packet[10]==expected and actuator.last_sent_ns==100
    previous=actuator.last_packet;transport.fail=True
    with pytest.raises(OSError): actuator.apply(DriveCommand(0,0,100,200))
    assert actuator.last_packet==previous  # A failed neutral send must never be reported as successful.


def test_left_and_right_steering_calibrate_separately():
    from racecar.hardware.transport import ActuatorCalibration
    from racecar.models import DriveCommand
    def wheel(calibration,steering): return calibration.encode(DriveCommand(steering,0.,0,1))[9]
    old=ActuatorCalibration(96,128,160,128,144,1.,1.,0,4)
    assert [wheel(old,s) for s in (-1.,-.5,0.,.5,1.)]==[96,112,128,144,160]
    # Center moved to where the car really drives straight; the sides differ.
    new=ActuatorCalibration(96,118,160,128,144,1.,1.,0,4,6,2)
    assert [wheel(new,s) for s in (-1.,-.01,0.,.01,1.)]==[96,112,118,120,160]
    shared=ActuatorCalibration(96,128,160,128,144,1.,1.,5,4)
    assert (wheel(shared,-.001),wheel(shared,.001))==(123,133)
    for bad in ((22,None),(None,-1),(1.5,None)):
        with pytest.raises(ValueError): ActuatorCalibration(96,118,160,128,144,1.,1.,0,4,*bad)
