"""Build the second hardware profile only from values that were physically checked.

Inputs, all local: raised-wheel steering steps, floor runs, raised STOP checks and the
phone measurements of those runs. The original profile is read and never written.
"""
from datetime import datetime,timezone
import json
from pathlib import Path

import numpy as np

from .floor_run import _recent
from .process import FLOOR_STEPS
from .steering_steps import STEERING_STEPS,allowed,side_of

THROTTLES=(144,*FLOOR_STEPS)
EVIDENCE_AGE_S=14*24*3600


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


def build(original,measurements,steps_folder):
    rows=usable(measurements);left,right=steering_limits(rows,steps_folder)
    straight,slope,worst=steering_response(rows,left,right)
    profile=json.loads(json.dumps(original));now=datetime.now(timezone.utc).isoformat()
    profile['actuator_calibration'].update(steering_left=left,steering_center=straight,steering_right=right,steering_limit=1.,
        steering_deadband=0,steering_deadband_left=None,steering_deadband_right=None,throttle_forward=144,throttle_limit=1.)
    profile['steering_response']={'straight_byte':straight,'curvature_per_byte':round(slope,6)}
    profile['race_throttle_limit']=1.
    profile['measured_limits']={'steering_bytes':[left,right],'throttle_bytes':[144],'built_utc':now,
        'runs':[{'byte':b,'curvature_per_cm':round(c,4)} for b,c in rows],'worst_fit_error_per_cm':round(worst,4)}
    profile['verification_evidence']['steering_verified']={'observed_utc':now,'owner_observation':
        f'Raised-wheel steps and canvas runs: left {left}, straight {straight}, right {right}.'}
    profile['notes']='Built by scripts/build_profile_v2 from physical measurements. Do not edit by hand.'
    return profile


def clean_lap_problem(session,limit):
    """Why this recording does not show a clean run at the current limit; '' if it does."""
    session=Path(session)
    try: info=json.loads((session/'session.json').read_text(encoding='utf-8'))
    except (OSError,ValueError): return f'No readable recording in {session}'
    meta=info.get('metadata') or {}
    if meta.get('mode')!='physical-race': return 'Not a physical race'
    if info.get('error') or meta.get('run_error'): return f"The run ended with a fault: {meta.get('run_error') or info.get('error')}"
    highest=0
    with (session/'diagnostics.jsonl').open(encoding='utf-8') as file:
        for line in file:
            sent=(json.loads(line).get('evidence') or {}).get('last_udp_send') or {}
            highest=max(highest,sent.get('transmitted_throttle_byte') or 0)
    return '' if highest==limit else f'This run used at most byte {highest}, not {limit}'


def change_throttle(profile,byte,floor_folder,session=None):
    """One verified step up after a clean lap, or any step back down."""
    if byte not in THROTTLES: raise ValueError(f'Only these throttle limits exist: {THROTTLES}')
    current=profile['actuator_calibration']['throttle_forward']
    if byte>current:
        if THROTTLES.index(byte)!=THROTTLES.index(current)+1: raise PermissionError('Raise the limit one step at a time')
        if session is None: raise PermissionError(f'Name the recording of a clean lap at {current} (--clean-lap)')
        if problem:=clean_lap_problem(session,current): raise PermissionError(problem)
        if not _recent(floor_folder,lambda r:r.get('raised_stop_check') and r.get('operator_saw_stop') is True
                       and r['plan']['throttle']==byte,EVIDENCE_AGE_S):
            raise PermissionError(f'No passed raised-wheel STOP check at {byte}')
        if not _recent(floor_folder,lambda r:not r.get('raised_stop_check') and r.get('outcome')=='completed'
                       and r['plan']['throttle']==byte,EVIDENCE_AGE_S):
            raise PermissionError(f'No completed floor run at {byte}')
    changed=json.loads(json.dumps(profile));changed['actuator_calibration']['throttle_forward']=byte
    limits=changed['measured_limits'];limits['throttle_bytes']=sorted({*limits['throttle_bytes'],byte})
    if byte>current: limits.setdefault('clean_laps',{})[str(current)]=Path(session).name
    return changed
