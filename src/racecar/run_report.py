"""What one recorded run did, from its own onboard measurements only.

Distance, turning and speed come from the floor motion stored for every frame; the
lane position compares the car outline with the dashes it had just seen. These are
estimates: laps are counted from a full turn that ends in the starting direction, and
only the external video proves that the car stayed inside the lines.
"""
import json
import math
from pathlib import Path

import numpy as np

from .control.floor import HALF_LANE_CM,HALF_WIDTH_CM,NOSE_CM
from .perception.ground import DEFAULT_HORIZON,FOCAL
from .perception.motion import AXLE_BEHIND_CAMERA_CM,CAMERA_HEIGHT_CM

REAR_CM=-1.5
LAP_CM=(200.,550.)      # Plausible length of one lap of the assignment tracks.
TURN=.03                # 1/cm; a radius below 33 cm counts as a turn.


def load(session):
    """Finalized session info and one row per new camera decision of the driven part."""
    session=Path(session);info=json.loads((session/'session.json').read_text(encoding='utf-8'));rows=[];seen=set()
    with (session/'diagnostics.jsonl').open(encoding='utf-8') as file:
        for line in file:
            row=json.loads(line);source=row.get('evidence_source_frame')
            if row.get('phase')!='running' or source in seen: continue  # Held frames repeat old evidence.
            seen.add(source);rows.append(row)
    return info,rows


def _floor(row):
    """Detected dashes on the floor (cm from the rear axle), near ones only."""
    if row.get('state')!='measured' or not row.get('center'): return np.zeros((0,2))
    points=np.asarray(row['center'],float);below=(points[:,1]-(row['evidence'].get('horizon') or DEFAULT_HORIZON))*9/16
    points,below=points[below>.03],below[below>.03]
    floor=np.column_stack(((points[:,0]-.5)/below,FOCAL/below))*CAMERA_HEIGHT_CM;floor[:,1]+=AXLE_BEHIND_CAMERA_CM
    return floor[floor[:,1]<24]


def measure(rows):
    """Travelled path of the rear axle and, where the dashes were seen, the lane margin."""
    t=[];s=[];yaw=[];speed=[];margin=[];reliable=0;x=z=heading=way=0.;v=k=0.;clock=0.;marks=[]
    for row in rows:
        motion=(row.get('evidence') or {}).get('motion')
        if motion:
            dt=motion['dt_s']
            if motion['reliable']:
                forward=max(0.,motion['forward_cm']);turn=motion['yaw_rad'];reliable+=1
                v+=(forward/dt-v)*min(1.,dt/.12);k+=((turn/forward if forward>.1 else k)-k)*min(1.,forward/3)
            else: forward,turn=v*dt,k*v*dt
            middle=heading+turn/2;x+=forward*math.sin(middle);z+=forward*math.cos(middle);heading+=turn;way+=forward;clock+=dt
        c,sn=math.cos(heading),math.sin(heading)
        points=_floor(row)
        if len(points):
            marks.append((clock,np.column_stack((x+points[:,0]*c+points[:,1]*sn,z-points[:,0]*sn+points[:,1]*c))))
        marks=[m for m in marks if clock-m[0]<4.]
        t.append(clock);s.append(way);yaw.append(heading);speed.append(v)
        room=math.nan
        if marks and v>1:
            near=np.vstack([m[1] for m in marks])-(x,z);near=np.column_stack((near[:,0]*c-near[:,1]*sn,near[:,0]*sn+near[:,1]*c))
            near=near[(near[:,1]>-4)&(near[:,1]<12)&(np.abs(near[:,0])<9)]
            if len(near)>=6 and near[:,1].min()<0 and near[:,1].max()>NOSE_CM-1:
                fit=np.polyfit(near[:,1],near[:,0],2);left=np.abs(near[:,0]-np.polyval(fit,near[:,1]))
                keep=left<=np.median(left)*2.5+.2;fit=np.polyfit(near[keep,1],near[keep,0],2)
                ends=np.array([REAR_CM,NOSE_CM/2,NOSE_CM]);slope=np.polyval(np.polyder(fit),ends)
                away=(np.abs(np.polyval(fit,ends))+HALF_WIDTH_CM)/np.sqrt(1+slope**2)
                room=(row['evidence'].get('half_lane_cm') or HALF_LANE_CM)-float(away.max())
        margin.append(room)
    return {k:np.array(v) for k,v in dict(t=t,s=s,yaw=yaw,speed=speed,margin=margin).items()}|{'reliable':reliable/max(1,len(rows))}


def lap_length(path):
    """Measured cm until the pattern of bends repeats, or None before it did.

    The real car's measured turning is up to 40% too small (.62 of a full turn per lap
    in run 20261229_180320), so laps are counted by the shape of the track. Two equal
    halves of a lap also repeat, but turn less than a lap does.
    """
    s,yaw=path['s'],path['yaw'];step=2.
    if not len(s) or s[-1]<LAP_CM[0]+60: return None
    grid=np.arange(0,s[-1],step);way,first=np.unique(s,return_index=True);turned=np.interp(grid,way,yaw[first])
    wide=int(12/step);bend=(turned[wide:]-turned[:-wide])/12;best=(.6,None)
    for lag in range(int(LAP_CM[0]/step),min(int(LAP_CM[1]/step),len(bend)-int(60/step))):
        a,b=bend[:-lag],bend[lag:]
        if np.std(a)<.005 or np.std(b)<.005 or abs(np.median(turned[lag:]-turned[:-lag]))<.55*2*math.pi: continue
        same=float(np.corrcoef(a,b)[0,1])
        if same>best[0]+.03: best=(same,lag*step)  # The shortest one: two laps repeat as well.
        elif same>best[0] and best[1] and lag*step-best[1]<30: best=(same,lag*step)
    return best[1]


def lap_marks(path):
    """Row index at the end of every lap: a full turn since the last mark, back on a straight.

    Used until the track repeats, see `lap_length`; then laps are counted by their length.
    """
    s,yaw=path['s'],path['yaw'];marks=[];moving=np.flatnonzero(s>1)
    if not len(moving): return 0,marks
    start=last=int(moving[0])
    if lap:=lap_length(path):
        while s[last]+lap<=s[-1]: last=int(np.searchsorted(s,s[last]+lap));marks.append(last)
        return start,marks
    side=1 if yaw[-1]>=yaw[start] else -1
    for i in range(start,len(s)):
        turned=side*(yaw[i]-yaw[last]);way=s[i]-s[last]
        if way<LAP_CM[0] or turned<2*math.pi-.35: continue
        back=np.searchsorted(s,s[i]-4)
        if turned>=.97*2*math.pi or abs(yaw[i]-yaw[back])<.06:
            if way>LAP_CM[1]: break  # Not a lap of these tracks; do not guess.
            marks.append(i);last=i
    return start,marks


def analyze(session):
    info,rows=load(session);meta=info.get('metadata') or {};path=measure(rows)
    result={'session':info.get('session_id') or Path(session).name,'mode':meta.get('mode'),'laps':0,'lap_times_s':[],'four_laps_s':None,
            'error':meta.get('run_error') or info.get('error'),'throttle_limit':throttle_limit(meta)}
    bytes_=[((r.get('evidence') or {}).get('last_udp_send') or {}) for r in rows]
    result['highest_throttle_byte']=max((b.get('transmitted_throttle_byte') or 0 for b in bytes_),default=0)
    processing=[r['processing_ms'] for r in rows if r.get('processing_ms')]
    result['processing_ms']=round(float(np.median(processing)),1) if processing else None
    if not rows or path['s'][-1]<2:
        return result|{'distance_cm':0.,'seconds':0.,'average_cm_s':0.,'turn_cm_s':None,'straight_cm_s':None,'right_radius_cm':None,
                       'left_radius_cm':None,'margin_cm':None,'reliable_share':0.}
    t,s,yaw,speed=(path[k] for k in ('t','s','yaw','speed'));start,marks=lap_marks(path)
    times=np.diff([t[start]]+[t[i] for i in marks]);result.update(laps=len(marks),lap_times_s=[round(float(v),1) for v in times])
    if len(marks)>=4: result['four_laps_s']=round(float(min(sum(times[i:i+4]) for i in range(len(times)-3))),1)
    back=np.searchsorted(s,s-8);way=s-s[back];bend=np.where(way>4,(yaw-yaw[back])/np.maximum(way,1e-6),0.)
    turning,straight=np.abs(bend)>TURN,(np.abs(bend)<.01)&(s>15)
    room=path['margin'];room=[np.median(w[~np.isnan(w)]) for w in (room[max(0,i-2):i+3] for i in range(len(room))) if (~np.isnan(w)).sum()>=3]
    seconds=float(t[-1]-t[start])
    median=lambda mask:round(float(np.median(speed[mask])),1) if mask.sum()>5 else None
    radius=lambda side:round(1/float((side*bend).max())) if (side*bend).max()>TURN/2 else None
    return result|{'distance_cm':round(float(s[-1])),'seconds':round(seconds,1),'average_cm_s':round(float(s[-1]-s[start])/max(.1,seconds),1),
        'turn_cm_s':median(turning),'straight_cm_s':median(straight),'right_radius_cm':radius(1),'left_radius_cm':radius(-1),
        'margin_cm':round(float(min(room)),1) if room else None,'reliable_share':round(path['reliable'],2)}


def throttle_limit(meta):
    """Byte limit the controller of this run used, or None for older recordings."""
    config=meta.get('controller') or {}
    if 'throttle_span' not in config: return None
    return round(128+config['throttle_dead']+config['throttle_span']*config['max_throttle'])
