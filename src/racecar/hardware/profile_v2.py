"""Build the second hardware profile only from values that were physically checked.

Steering: the raised-wheel steps give both ends; the straight byte and the effect per
byte were measured in the recordings of 20261229, and the controller keeps correcting
both from its own motion. Phone measurements of floor runs can replace them.
Throttle: 144, then one step at a time after a clean recorded lap and a raised STOP
check. The original profile is read and never written.
"""
from datetime import datetime,timezone
import json
from pathlib import Path

import numpy as np

from .floor_run import _recent
from ..control.floor import SPEED_STEPS,STRAIGHT_BYTE,FloorConfig
from ..run_report import analyze
from .process import RACE_STEPS
from .steering_steps import STEERING_STEPS,allowed,side_of,verified_limit
from .transport import load_verified_profile

THROTTLES=(144,*RACE_STEPS)
STOP_CHECK_AGE_S=24*3600


def usable(measurements):
    """(byte, signed curvature 1/cm) of every run at 144 that shows its turning clearly."""
    rows=[]
    for m in measurements:
        if m.get('error') or m.get('wheel') is None or m.get('throttle')!=144: continue
        if m.get('direction')=='straight' and m.get('distance_cm',0)>=20: rows.append((m['wheel'],0.))
        elif m.get('radius_reliable') and m.get('direction') in {'left','right'}:
            rows.append((m['wheel'],(1 if m['direction']=='right' else -1)/m['radius_cm']))
    return rows


def steering_limits(rows,steps_folder):
    """Per side, the widest measured byte that still turned tighter than the one before."""
    result={}
    for side,sign in (('left',-1),('right',1)):
        start=STEERING_STEPS[side][0];measured={}
        for byte,curvature in rows:
            if side_of(byte)==side: measured.setdefault(byte,[]).append(sign*curvature)
        best=start;tightest=float(np.mean(measured[start])) if start in measured else 0.
        for byte in STEERING_STEPS[side][1:]:
            if byte in measured and allowed(steps_folder,byte) and np.mean(measured[byte])>1.03*tightest and np.mean(measured[byte])>0:
                best,tightest=byte,float(np.mean(measured[byte]))
        result[side]=best
    return result['left'],result['right']


def steering_response(rows,left,right):
    """Straight byte and curvature per byte: a line through the runs inside the limits."""
    inside=[(b,c) for b,c in rows if left<=b<=right];bytes_=[b for b,_ in inside]
    if len(inside)<4 or len(set(bytes_))<3 or max(bytes_)<150 or min(bytes_)>112:
        raise ValueError('Not enough clear runs at 144: at least 4, with 3 different bytes, on both sides of straight')
    b,c=np.array(inside,float).T;slope,offset=np.polyfit(b,c,1);straight=-offset/slope if slope else 0.
    worst=float(np.abs(slope*b+offset-c).max())
    if not .0005<=slope<=.0016 or not 108<=straight<=130 or worst>.012:
        raise ValueError(f'The runs contradict each other: straight {straight:.0f}, {slope:.5f} per byte, worst error {worst:.3f}/cm. '
                         'Look at the check pictures and repeat the odd run')
    return round(straight),float(slope),worst


def build(original,steps_folder,measurements=None):
    """`measurements` are optional phone results; without them the raised steps decide."""
    if measurements is None:
        left,right=(verified_limit(steps_folder,side) for side in ('left','right'))
        rows,straight,slope,worst=[],STRAIGHT_BYTE,FloorConfig.curvature_per_byte,0.
        source='Raised-wheel steps; straight byte from the recordings of 20261229'
    else:
        rows=usable(measurements);left,right=steering_limits(rows,steps_folder)
        straight,slope,worst=steering_response(rows,left,right);source='Raised-wheel steps and canvas runs'
    profile=json.loads(json.dumps(original));now=datetime.now(timezone.utc).isoformat()
    profile['actuator_calibration'].update(steering_left=left,steering_center=straight,steering_right=right,steering_limit=1.,
        steering_deadband=0,steering_deadband_left=None,steering_deadband_right=None,throttle_forward=144,throttle_limit=1.)
    profile['steering_response']={'straight_byte':straight,'curvature_per_byte':round(slope,6)}
    profile['race_throttle_limit']=1.
    profile['measured_limits']={'steering_bytes':[left,right],'throttle_bytes':[144],'built_utc':now,
        'runs':[{'byte':b,'curvature_per_cm':round(c,4)} for b,c in rows],'worst_fit_error_per_cm':round(worst,4)}
    profile['verification_evidence']['steering_verified']={'observed_utc':now,'owner_observation':
        f'{source}: left {left}, straight {straight}, right {right}.'}
    profile['notes']='Built by scripts/build_profile_v2 from physical measurements. Do not edit by hand.'
    return profile


def clean_lap_problem(session,limit):
    """Why this recording does not show a lap without a fault at the current limit; '' if it does.

    Whether the whole car stayed between the lines is for the operator to say.
    """
    try: run=analyze(session)
    except (OSError,ValueError,KeyError): return f'No readable recording in {session}'
    if run['mode']!='physical-race': return 'Not a physical race'
    if run['error']: return f"The run ended with a fault: {run['error']}"
    if run['throttle_limit']!=limit: return f"This run was driven with limit {run['throttle_limit']}, not {limit}"
    return '' if run['laps'] else 'No full lap was measured in this run'


def change_throttle(profile,byte,floor_folder,session=None):
    """One verified step up after a clean lap, or any step back down."""
    if byte not in THROTTLES: raise ValueError(f'Only these throttle limits exist: {THROTTLES}')
    current=profile['actuator_calibration']['throttle_forward']
    if byte>current:
        if THROTTLES.index(byte)!=THROTTLES.index(current)+1: raise PermissionError('Raise the limit one step at a time')
        if session is None: raise PermissionError(f'Name the recording of a clean lap at {current} (--clean-lap)')
        if problem:=clean_lap_problem(session,current): raise PermissionError(problem)
        if not _recent(floor_folder,lambda r:r.get('raised_stop_check') and r.get('operator_saw_stop') is True
                       and r['plan']['throttle']==byte,STOP_CHECK_AGE_S):
            raise PermissionError(f'No passed raised-wheel STOP check at {byte}')
    changed=json.loads(json.dumps(profile));changed['actuator_calibration']['throttle_forward']=byte
    limits=changed['measured_limits'];limits['throttle_bytes']=sorted({*limits['throttle_bytes'],byte})
    if byte>current: limits.setdefault('clean_laps',{})[str(current)]=Path(session).name
    return changed


def change_speed(profile,step,session=None):
    """One target speed up after a clean lap at the highest throttle limit, or any step back down."""
    if step not in SPEED_STEPS: raise ValueError(f'Only these target speeds exist: {SPEED_STEPS}')
    now=SPEED_STEPS.index(speed_step(profile));limit=profile['actuator_calibration']['throttle_forward']
    if SPEED_STEPS.index(step)>now:
        if SPEED_STEPS.index(step)!=now+1: raise PermissionError('Raise the target speed one step at a time')
        if limit!=THROTTLES[-1]: raise PermissionError(f'Target speeds rise only at throttle limit {THROTTLES[-1]}')
        if session is None or (problem:=clean_lap_problem(session,limit)): raise PermissionError(problem if session else 'Name the recording of a clean lap')
    return {**json.loads(json.dumps(profile)),'target_speed_cms':list(step)}


def speed_step(profile): return tuple(profile.get('target_speed_cms',SPEED_STEPS[0]))


def save(profile,target):
    """Check with the loader that driving uses, then replace; the last version is kept."""
    target=Path(target);fresh=target.with_suffix('.new')
    fresh.write_text(json.dumps(profile,indent=2,ensure_ascii=False),encoding='utf-8')
    try: load_verified_profile(fresh)
    except Exception: fresh.unlink();raise
    if target.exists(): target.with_suffix('.previous.json').write_bytes(target.read_bytes())
    fresh.replace(target)
