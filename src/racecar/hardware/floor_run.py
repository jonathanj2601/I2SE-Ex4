"""One short, fixed-command floor run for measuring turning radius and speed.

Open loop and blind: no camera is involved, so the operator is the lane keeper.
It adds no transport and no range: the existing supervised actuator process sends
the commands, limited by the owner's verified profile, its watchdog and STOP.
"""
from dataclasses import asdict,dataclass
import json
from pathlib import Path
import time

from ..models import DriveCommand
from .process import ActuatorProcess
from .transport import load_verified_profile

SETTLE_S=.30  # Wheels turn to the requested angle before the motor starts.
FLOOR_ACK='FLOOR CLEAR; SWITCH READY'


@dataclass(frozen=True)
class FloorPlan:
    wheel: int=128
    throttle: int=140
    seconds: float=1.

    def __post_init__(self):
        if type(self.wheel) is not int or not 96<=self.wheel<=160:
            raise ValueError('Floor runs stay inside the verified steering range 96-160')
        if type(self.throttle) is not int or not 128<=self.throttle<=144:
            raise ValueError('Floor runs stay inside the throttle range 128-144; no reverse')
        if not .2<=self.seconds<=4.: raise ValueError('A floor run lasts 0.2-4.0 seconds')


def _amount(byte,center,end,deadband):
    offset=abs(byte-center)
    if not offset: return 0.
    # A tiny request selects the first byte above the deadband.
    return max(1e-6,min(1.,(offset-deadband)/(abs(end-center)-deadband)))


def normalized(plan,calibration):
    """Commands that the verified calibration encodes to exactly these bytes."""
    c=calibration
    left=(plan.wheel<c.steering_center)==(c.steering_left<c.steering_center)
    steering=_amount(plan.wheel,c.steering_center,c.steering_left if left else c.steering_right,
                     c.steering_deadband)/c.steering_limit*(-1 if left else 1)
    throttle=_amount(plan.throttle,c.throttle_neutral,c.throttle_forward,c.throttle_deadband)/c.throttle_limit
    if abs(steering)>1 or throttle>1: raise ValueError('Requested bytes exceed the limits of the verified profile')
    packet=c.encode(DriveCommand(steering,throttle,0,1))
    if (packet[9],packet[10])!=(plan.wheel,plan.throttle):
        raise ValueError(f'The verified profile cannot send {plan.wheel}/{plan.throttle}; nearest is {packet[9]}/{packet[10]}')
    return steering,throttle


def run_floor(plan,report,*,profile=None,calibration=None,journal=None,floor_ack='',arm_ack='',
              stop_requested=lambda:False):
    """Run once and always finish neutral. `journal` replaces the network in tests."""
    if journal is None:
        if floor_ack!=FLOOR_ACK or arm_ack!='ARM REAL CAR':
            raise PermissionError('A floor run requires a clear floor, a reachable switch and deliberate arming')
        _,calibration,_=load_verified_profile(profile)
    steering,throttle=normalized(plan,calibration)
    # The supervisor process also ends the run by itself if this process hangs.
    options={'race_duration_s':SETTLE_S+plan.seconds+.25}
    process=(ActuatorProcess(journal=journal,**options) if journal is not None else
             ActuatorProcess(profile=profile,authorized=True,operator_present=True,arm_ack=arm_ack,**options))
    outcome='completed';sent=[];moving_s=0.
    try:
        process.start();process.arm(operator_confirmed=True)
        begin=time.monotonic();motor_on=begin+SETTLE_S;end=motor_on+plan.seconds
        while (now:=time.monotonic())<end:
            if stop_requested(): outcome='operator-stop';break
            state=process.snapshot()
            if state['state']=='fault': outcome='fault: '+state['reason'];break
            if state.get('transmitted_ns') and (not sent or sent[-1]['ns']!=state['transmitted_ns']):
                sent.append({'ns':state['transmitted_ns'],'wheel':state['transmitted_wheel_byte'],
                             'throttle':state['transmitted_throttle_byte']})
            stamp=time.monotonic_ns()
            # Open loop: this heartbeat only proves that the operator loop is alive.
            process.submit(DriveCommand(steering,throttle if now>=motor_on else 0.,stamp,stamp+150_000_000),stamp)
            time.sleep(.02)
        moving_s=max(0.,time.monotonic()-motor_on)
    except KeyboardInterrupt: outcome='operator-stop'
    finally:
        process.stop();process.close()
    result={'plan':asdict(plan),'outcome':outcome,'motor_command_s':round(moving_s,3),'transmitted':sent,
            'physical_result_verified':False,
            'note':'Transmission is not motion. Record the distances you measured on the floor.'}
    report=Path(report);report.parent.mkdir(parents=True,exist_ok=True)
    report.write_text(json.dumps(result,indent=2),encoding='utf-8')
    return result
