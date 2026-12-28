import math
import pytest

from racecar.control.predictive import ControllerConfig, PredictiveController
from racecar.hardware.protocol import BASE_PACKET, build_packet
from racecar.hardware.safety import MockActuator, SafetySupervisor
from racecar.models import DriveCommand, SafetyState
from racecar.perception.vision import RoadObservation


def observation(offset=0,state="measured",confidence=.95):
    return RoadObservation(1,state,confidence,"dark-markings",
                           [(0.5+offset,.9),(.5+offset,.75),(.5+offset,.6)])


@pytest.mark.parametrize("offset,sign",[(-.1,-1),(0,0),(.1,1)])
def test_image_space_direction(offset,sign):
    plan=PredictiveController().plan(observation(offset),1_000_000_000)
    assert (plan.command.steering*sign>0) if sign else plan.command.steering==0
    assert plan.method=="image-space"


def test_unreliable_observation_stops_without_smoothing_delay():
    controller=PredictiveController()
    controller.plan(observation(.2),1_000_000_000)
    result=controller.plan(observation(state="predicted"),1_050_000_000)
    assert result.command.throttle==0 and result.method=="stopped"


def test_curvature_reduces_speed():
    straight=PredictiveController().plan(observation(),1)
    curve=observation()
    curve.center=[(.5,.9),(.65,.75),(.8,.6)]
    bend=PredictiveController().plan(curve,1)
    assert bend.command.throttle<straight.command.throttle


def test_packet_template_offsets_and_no_mutation():
    packet=build_packet(100,140)
    assert len(packet)==16 and packet[9]==100 and packet[10]==140
    assert packet[14]==100^140^128
    assert build_packet()==BASE_PACKET
    with pytest.raises(ValueError): build_packet(-1,128)


def running_supervisor(**kwargs):
    now=[1_000_000_000]
    actuator=MockActuator()
    supervisor=SafetySupervisor(actuator,clock=lambda:now[0],**kwargs)
    supervisor.arm(operator_confirmed=True)
    supervisor.start()
    return supervisor,actuator,now


def test_disarmed_start_and_unverified_physical_arming_fail():
    supervisor=SafetySupervisor(MockActuator(),physical=True)
    assert supervisor.state==SafetyState.DISARMED
    with pytest.raises(PermissionError): supervisor.arm(operator_confirmed=True)
    with pytest.raises(RuntimeError): supervisor.start()


def test_command_expiry_latches_fault_and_rejects_resume():
    supervisor,actuator,now=running_supervisor()
    assert supervisor.submit(DriveCommand(.2,.3,now[0],now[0]+100_000_000),now[0])
    supervisor.tick()
    assert actuator.commands[-1].throttle==.3
    now[0]+=100_000_000
    supervisor.tick()
    assert supervisor.state==SafetyState.FAULT
    assert actuator.commands[-1].throttle==0
    assert not supervisor.submit(DriveCommand(0,.3,now[0],now[0]+10),now[0])
    with pytest.raises(RuntimeError): supervisor.arm(operator_confirmed=True)
    supervisor.stop("shutdown")
    assert supervisor.state==SafetyState.FAULT


def test_stale_frame_and_future_frame_fail():
    for offset in (-300_000_000,1):
        supervisor,actuator,now=running_supervisor()
        assert not supervisor.submit(DriveCommand(0,.2,now[0],now[0]+1_000_000_000),now[0]+offset)
        assert supervisor.state==SafetyState.FAULT
        assert actuator.commands[-1].throttle==0


def test_race_deadline_and_communication_failure():
    supervisor,actuator,now=running_supervisor(race_duration_s=.1)
    supervisor.submit(DriveCommand(0,.2,now[0],now[0]+1_000_000_000),now[0])
    now[0]+=100_000_000
    supervisor.tick()
    assert supervisor.state==SafetyState.STOPPED and supervisor.reason=="race-finished"
    supervisor,actuator,now=running_supervisor()
    supervisor.submit(DriveCommand(0,.2,now[0],now[0]+1_000_000_000),now[0])
    def failed(_): raise OSError("injected send failure")
    actuator.apply=failed
    supervisor.tick()
    assert supervisor.state==SafetyState.FAULT


def test_parameter_and_calibration_validation():
    with pytest.raises(ValueError): ControllerConfig(max_throttle=math.nan)
    with pytest.raises(ValueError): PredictiveController(image_to_ground=[[0]*3]*3)


@pytest.mark.parametrize('confidence',[math.nan,math.inf,-.1,1.1])
def test_invalid_confidence_never_produces_motion(confidence):
    plan=PredictiveController().plan(observation(confidence=confidence),1)
    assert plan.command.throttle==0


def test_degenerate_or_out_of_frame_path_stops():
    for points in [[(.5,.8)]*3,[(.5,.9),(.6,.75),(1.2,.6)]]:
        obs=observation();obs.center=points
        plan=PredictiveController().plan(obs,1)
        assert plan.command.throttle==0
