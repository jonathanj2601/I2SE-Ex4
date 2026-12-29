"""One short, fixed-command floor run for measuring turning radius and speed.

Open loop and blind: no camera is involved, so the operator is the lane keeper.
It adds no transport and no range: the existing supervised actuator process sends
the commands, limited by the owner's verified profile, its watchdog and STOP.
"""
from dataclasses import asdict,dataclass,replace
import json
from pathlib import Path
import time

from ..models import DriveCommand
from .process import FLOOR_STEPS,RACE_STEPS,ActuatorProcess
from .steering_steps import STEERING_STEPS,allowed,side_of
from .transport import load_verified_profile

SETTLE_S=.30  # Wheels turn to the requested angle before the motor starts.
FLOOR_ACK='FLOOR CLEAR; SWITCH READY'
RAISED_ACK='WHEELS RAISED; SWITCH READY'
CHECK_VALID_S=4*3600  # A STOP check counts for the same session only.


@dataclass(frozen=True)
class FloorPlan:
    wheel: int=128
    throttle: int=140
    seconds: float=1.
    above_144: bool=False  # Explicit opt-in to one approved step.
    wide_steering: bool=False  # Explicit opt-in to a raised-wheel verified step.

    def __post_init__(self):
        if self.wide_steering:
            if type(self.wheel) is not int or self.wheel not in STEERING_STEPS[side_of(self.wheel)][1:]:
                raise ValueError('Wide steering has only the approved steps 168-208 right and 88-64 left')
        elif type(self.wheel) is not int or not 96<=self.wheel<=160:
            raise ValueError('Floor runs stay inside the verified steering range 96-160')
        if self.above_144:
            if type(self.throttle) is not int or self.throttle not in RACE_STEPS:
                raise ValueError(f'Above 144 only the approved steps {RACE_STEPS} exist')
            if not .2<=self.seconds<=1.: raise ValueError('A run above 144 lasts at most one second')
        elif type(self.throttle) is not int or not 128<=self.throttle<=144:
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
    end,deadband=c.steering_side(left)
    steering=_amount(plan.wheel,c.steering_center,end,deadband)/c.steering_limit*(-1 if left else 1)
    throttle=_amount(plan.throttle,c.throttle_neutral,c.throttle_forward,c.throttle_deadband)/c.throttle_limit
    if abs(steering)>1 or throttle>1: raise ValueError('Requested bytes exceed the limits of the verified profile')
    packet=c.encode(DriveCommand(steering,throttle,0,1))
    if (packet[9],packet[10])!=(plan.wheel,plan.throttle):
        raise ValueError(f'The verified profile cannot send {plan.wheel}/{plan.throttle}; nearest is {packet[9]}/{packet[10]}')
    return steering,throttle


def _recent(folder,test,age_s=CHECK_VALID_S):
    for path in sorted(Path(folder).glob('*.json'),reverse=True):
        try: result=json.loads(path.read_text(encoding='utf-8'))
        except (OSError,ValueError): continue
        if 0<=time.time()-result.get('finished_unix_s',0)<=age_s and test(result): return True
    return False


def opened(plan,calibration):
    """The verified calibration, extended only by the steps this plan opted in to."""
    if plan.above_144: calibration=replace(calibration,throttle_forward=plan.throttle,throttle_limit=1.)
    if plan.wide_steering:
        end='steering_right' if (plan.wheel>128)==(calibration.steering_right>calibration.steering_center) else 'steering_left'
        calibration=replace(calibration,**{end:plan.wheel},steering_limit=1.)
    return calibration


def missing_step_evidence(plan,folder,steering_folder=None):
    """What must happen before this step may drive on the floor; '' when allowed."""
    if plan.wide_steering and not allowed(steering_folder or Path(folder).parent/'steering_steps',plan.wheel):
        return f'Verify {plan.wheel} with raised wheels first (scripts\\steering_steps.cmd {side_of(plan.wheel)})'
    if not plan.above_144: return ''
    if plan.throttle not in FLOOR_STEPS: return f'{plan.throttle} has only the raised-wheel STOP check, no blind floor run'
    if not _recent(folder,lambda r:r.get('raised_stop_check') and r.get('operator_saw_stop') is True
                   and r['plan']['throttle']==plan.throttle):
        return f'Raise the wheels and pass the STOP check at {plan.throttle} first (--raised-stop-check)'
    index=FLOOR_STEPS.index(plan.throttle)
    if index and not _recent(folder,lambda r:not r.get('raised_stop_check') and r.get('outcome')=='completed'
                             and r['plan']['throttle']==FLOOR_STEPS[index-1]):
        return f'Drive the previous step {FLOOR_STEPS[index-1]} on the floor first'
    return ''


def run_floor(plan,report,*,profile=None,calibration=None,journal=None,floor_ack='',arm_ack='',
              stop_requested=lambda:False,raised_stop_check=False):
    """Run once and always finish neutral. `journal` replaces the network in tests.

    With `raised_stop_check` the wheels are off the floor and STOP is pressed by
    this function halfway through; the operator then reports what the wheels did.
    """
    if raised_stop_check and plan.wide_steering: raise ValueError('The STOP check keeps the wheels near straight')
    if journal is None:
        if floor_ack!=(RAISED_ACK if raised_stop_check else FLOOR_ACK) or arm_ack!='ARM REAL CAR':
            raise PermissionError('A floor run requires a clear floor, a reachable switch and deliberate arming')
        _,calibration,_=load_verified_profile(profile)
    if not raised_stop_check:
        missing=missing_step_evidence(plan,Path(report).parent)
        if missing: raise PermissionError(missing)
    steering,throttle=normalized(plan,opened(plan,calibration))
    # The supervisor process also ends the run by itself if this process hangs.
    options={'race_duration_s':SETTLE_S+plan.seconds+.25,'floor_step':plan.throttle if plan.above_144 else None,
             'steering_step':plan.wheel if plan.wide_steering else None}
    process=(ActuatorProcess(journal=journal,**options) if journal is not None else
             ActuatorProcess(profile=profile,authorized=True,operator_present=True,arm_ack=arm_ack,**options))
    outcome='completed';sent=[];moving_s=0.
    try:
        process.start();process.arm(operator_confirmed=True)
        begin=time.monotonic();motor_on=begin+SETTLE_S;end=motor_on+plan.seconds
        while (now:=time.monotonic())<end:
            if raised_stop_check and now>=motor_on+plan.seconds/2: outcome='automatic-stop';break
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
            'raised_stop_check':raised_stop_check,'operator_saw_stop':None,'finished_unix_s':time.time(),
            'physical_result_verified':False,
            'note':'Transmission is not motion. Record the distances you measured on the floor.'}
    report=Path(report);report.parent.mkdir(parents=True,exist_ok=True)
    report.write_text(json.dumps(result,indent=2),encoding='utf-8')
    return result


def confirm_raised_stop(report,saw_stop):
    """Store what the operator saw; only a clear yes unlocks the floor step."""
    report=Path(report);result=json.loads(report.read_text(encoding='utf-8'))
    if not result.get('raised_stop_check'): raise ValueError('Not a raised-wheel STOP check')
    result['operator_saw_stop']=bool(saw_stop) and result['outcome']=='automatic-stop'
    report.write_text(json.dumps(result,indent=2),encoding='utf-8')
    return result['operator_saw_stop']
