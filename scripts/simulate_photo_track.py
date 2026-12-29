"""Closed-loop laps in camera pictures rendered from photos of the real tracks.

The same perception, controller and byte mapping as on the car drive a simulated car.
Camera geometry, delay, steering per byte and the slowdown in turns come from the
owner's recordings; the true position is used only for scoring. This is a simulation: it does not prove a physical lap.

Photos are private: local/track_photos/tracks.json holds, per track, the photo, the
four canvas corners (top-left, clockwise) and the size in cm.

Usage: simulate_photo_track.py [--track 1 2] [--speed 13.5] [--laps 1] ...
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import itertools
import json
import os
from pathlib import Path
import sys

os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
import cv2
import numpy as np

W,H,PX=640,360,8
FOCAL,CAMERA_CM,HORIZON=253.,3.35,.595*H   # Measured from recordings and track sizes.
CAMERA_AHEAD_CM=5.                         # Ahead of the rear axle; 3.6-6.2 fits the recordings.
DT=.04


class Track:
    def __init__(self,folder,number,clockwise=True):
        entry=json.loads((folder/'tracks.json').read_text(encoding='utf-8'))[str(number)]
        photo=cv2.imread(str(folder/entry['photo']));w,l=entry['size_cm']
        flat=cv2.getPerspectiveTransform(np.float32(entry['corners']),np.float32([(0,0),(w*PX,0),(w*PX,l*PX),(0,l*PX)]))
        self.floor=cv2.warpPerspective(photo,flat,(w*PX,l*PX),flags=cv2.INTER_CUBIC)
        ink=np.uint8(cv2.cvtColor(self.floor,cv2.COLOR_BGR2GRAY)<110)*255
        ink=cv2.morphologyEx(ink,cv2.MORPH_CLOSE,np.ones((5,5)))
        count,labels,stats,_=cv2.connectedComponentsWithStats(ink,8)
        lines=[i for i in range(1,count) if stats[i,3]>.45*l*PX and stats[i,2]>.2*w*PX]
        lines=[np.uint8(labels==i) for i in sorted(lines,key=lambda i:-max(stats[i,2],stats[i,3]))[:2]]
        areas=sorted(((self._filled(m),m) for m in lines),key=lambda pair:-int(pair[0].sum()))
        (outer_area,outer),(inner_area,inner)=areas
        self.edges=[cv2.distanceTransform(1-m,cv2.DIST_L2,5)/PX for m in (outer,inner)]
        self.lane=(outer_area>0)&(inner_area==0)
        half=np.uint8(((self.edges[1]<self.edges[0])&(outer_area>0))|(inner_area>0))
        contour=max(cv2.findContours(half,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)[0],key=len).reshape(-1,2).astype(float)
        smooth=np.column_stack([np.convolve(np.r_[contour[-20:,k],contour[:,k],contour[:20,k]],np.ones(41)/41,'valid') for k in (0,1)])
        closed=np.vstack((smooth,smooth[:1]));along=np.r_[0,np.cumsum(np.linalg.norm(np.diff(closed,axis=0),axis=1))]
        grid=np.arange(0,along[-1],PX/2);path=np.column_stack([np.interp(grid,along,closed[:,k]) for k in (0,1)])/PX
        x,y=path.T
        if (np.sum(x*np.roll(y,-1)-np.roll(x,-1)*y)>0)!=clockwise: path=path[::-1]
        self.path,self.length=path,along[-1]/PX
        ahead=np.roll(path,-3,0)-np.roll(path,3,0);self.direction=ahead/np.linalg.norm(ahead,axis=1)[:,None]

    @staticmethod
    def _filled(mask):
        filled=np.zeros_like(mask);cv2.drawContours(filled,cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)[0],-1,1,-1)
        return filled

    def margin(self,point):
        """Distance (cm) to the nearer lane line; negative outside the lane."""
        x,y=np.clip(np.int32(point*PX),0,(self.floor.shape[1]-1,self.floor.shape[0]-1))
        return min(float(e[y,x]) for e in self.edges)*(1 if self.lane[y,x] else -1)

    def start(self):
        """Beginning of the longest straight."""
        d=self.direction[::4]
        return 4*int(np.argmax([min(d[k]@d[(k+j)%len(d)] for j in range(18)) for k in range(len(d))]))

    def picture(self,position,heading,rng):
        d=np.array([np.cos(heading),np.sin(heading)]);r=np.array([-d[1],d[0]])
        world=np.array([[r[0],r[1],-r@position],[0,0,CAMERA_CM],[d[0],d[1],-d@position]])
        camera=np.array([[FOCAL,0,W/2],[0,FOCAL,HORIZON],[0,0,1]])
        seen=cv2.warpPerspective(self.floor,camera@world@np.diag([1/PX,1/PX,1]),(W,H),borderValue=(105,105,108))
        seen[:int(HORIZON)+2]=(120,125,130)
        return np.clip(cv2.GaussianBlur(seen,(3,3),0)+rng.normal(0,2.5,seen.shape),0,255).astype(np.uint8)


# Measured in recordings 20261229_033342, _033618 and _033744 at throttle 144:
# curvature (1/cm) is close to linear in the transmitted steering byte ...
CURVATURE_PER_BYTE,STRAIGHT_BYTE=.00084,119.
# ... and the car slows down when it turns tightly. Speed relative to the straight;
# nothing tighter than 1/23 cm was measured, so the last value is an assumption.
BEND,BEND_SPEED=(0.,.018,.026,.035),(1.,.93,.38,.30)
SPEED_LAG_S,STEERING_LAG_S=.6,.08
FIRST_MOVING_BYTE=134  # Assumed; speed above 144 is extrapolated on a straight line.
# Car outline from the rear axle; from photos of the car, not measured.
REAR_CM,NOSE_CM,HALF_WIDTH_CM=-1.5,6.5,1.75
OUTLINE=np.array([(x,y) for x in np.linspace(REAR_CM,NOSE_CM,5) for y in (-HALF_WIDTH_CM,HALF_WIDTH_CM)])


def run(case):
    cv2.setNumThreads(1)
    from racecar.control.floor import FloorController
    from racecar.hardware.transport import ActuatorCalibration
    from racecar.perception.vision import RoadPerception
    track=Track(Path(case['photos']),case['track'],not case['ccw']);rng=np.random.default_rng(case['seed'])
    left,center,right=case['steering']
    wire=ActuatorCalibration(steering_left=left,steering_center=center,steering_right=right,throttle_forward=case['throttle'],
                             throttle_deadband=4,steering_limit=1.,throttle_limit=1.)
    count=len(track.path);last=track.start() if case['start'] is None else int(case['start']/track.length*count)%count
    heading=float(np.arctan2(*track.direction[last][::-1]))
    position=track.path[last]-case['axle']*track.direction[last]
    vision,controller=RoadPerception(),make_controller(FloorController,wire)
    commands=[];steering=float(center);states={};v=0.;wobble=0.;full=0.
    progress=distance=0.;margins=[];worst=(9.,0.);outcome='time-limit';started=None;trace=[]
    for frame in range(int((track.length*case['laps']/case['speed']*3+8)/DT)):
        t=frame*DT;view=np.array([np.cos(heading),np.sin(heading)])
        picture=track.picture(position+case['axle']*view,heading,rng)
        if rng.random()>=case['drop']:
            seen=vision.process(picture,frame,t);plan=controller.plan(seen,int((t+1)*1e9)+35_000_000)
            packet=wire.encode(plan.command);commands.append((t,packet[9],max(0.,(packet[10]-FIRST_MOVING_BYTE)/(144-FIRST_MOVING_BYTE))))
            states[seen.state]=states.get(seen.state,0)+1
            if t>1 and plan.reason=='track-lost': outcome='track-lost';break
        for part in range(4):
            due=[c for c in commands[-25:] if c[0]<=t+part*DT/4-case['delay']];_,turn,throttle=due[-1] if due else (0,float(center),0.)
            steering+=(turn-steering)*min(1,DT/4/STEERING_LAG_S)
            wobble+=-wobble*DT/4/.5+rng.normal(0,1)*case['wobble']*np.sqrt(2*DT/4/.5)
            curvature=case['per_byte']*(steering-STRAIGHT_BYTE)+wobble
            kept=float(np.interp(abs(curvature),BEND,[1-(1-f)*case['slowdown'] for f in BEND_SPEED]))
            # Both agree at byte 144, the only one recorded: a share, or a fixed loss of speed.
            goal=case['speed']*(max(0.,throttle-1+kept) if case.get('fixed_loss') else throttle*kept)
            v+=(goal-v)*DT/4/SPEED_LAG_S;step=max(0.,v*float(np.clip(rng.normal(1,.25),.4,1.6))*DT/4)
            heading+=curvature*step;position=position+step*np.array([np.cos(heading),np.sin(heading)]);distance+=step
        d=np.array([np.cos(heading),np.sin(heading)]);body=position+(REAR_CM+NOSE_CM)/2*d
        nearest=int(np.argmin(((track.path-body)**2).sum(axis=1)));moved=(nearest-last+count//2)%count-count//2
        if abs(moved)<count//5: progress+=moved/count;last=nearest
        outline=position+OUTLINE[:,:1]*d+OUTLINE[:,1:]*np.array([-d[1],d[0]])
        whole=min(track.margin(p) for p in outline);margins.append(track.margin(body));full+=DT*(turn in (left,right))
        if whole<worst[0]: worst=(whole,nearest/count*track.length)
        trace.append((t,*position,heading,steering,v,whole))
        if started is None and distance>1: started=t
        if margins[-1]<-3: outcome='off-track';break
        if started is None and t>6: outcome='no-start';break
        if progress>=case['laps']: outcome='FINISHED';break
    seconds=max(DT,t-(started or 0))
    if outcome=='FINISHED' and worst[0]<0: outcome='line-crossed'
    if case['trace']: np.save(Path(case['trace'])/f"t{case['track']}_{case['label']}_v{case['speed']:g}_s{case['seed']}.npy",np.array(trace))
    return {**case,'outcome':outcome,'laps_done':round(progress,2),'seconds':round(seconds,1),'cm_s':round(distance/seconds,1),
            'margin_cm':round(float(worst[0]),1),'margin_at_cm':round(worst[1]),'full_steering_s':round(full,1),
            'end_at_cm':round(last/count*track.length),'travelled_cm':round(distance),'states':states}


def make_controller(controller,wire):
    from racecar.control import floor
    if not hasattr(floor.FloorConfig,'left_bytes'): return controller()  # Older checkout.
    return controller(floor.FloorConfig(**floor.steering_range(wire)))


def use_source(source):
    if source: sys.path.insert(0,str(Path(source)/'src'))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--photos',type=Path,default=ROOT/'local/track_photos')
    parser.add_argument('--track',type=int,nargs='+',default=[1])
    parser.add_argument('--speed',type=float,nargs='+',default=[13.5],help='cm/s on a straight at throttle 144')
    parser.add_argument('--throttle',type=int,default=144,help='throttle limit of the profile (byte)')
    parser.add_argument('--seed',type=int,nargs='+',default=[1])
    parser.add_argument('--laps',type=int,default=1)
    parser.add_argument('--ccw',action='store_true')
    parser.add_argument('--start',type=float,help='cm along the dashed line; default: start of the longest straight')
    parser.add_argument('--steering',default='96,128,160',help='profile bytes: left,center,right')
    parser.add_argument('--delay',type=float,default=.28,help='seconds from picture to the first effect')
    parser.add_argument('--per-byte',type=float,default=CURVATURE_PER_BYTE,help='curvature (1/cm) per steering byte')
    parser.add_argument('--wobble',type=float,default=.0025,help='slow random curvature (1/cm), as recorded')
    parser.add_argument('--slowdown',type=float,default=1.,help='share of the recorded slowdown in turns')
    parser.add_argument('--fixed-loss',action='store_true',help='turns cost a fixed speed above byte 144, not a share')
    parser.add_argument('--axle',type=float,default=CAMERA_AHEAD_CM,help='camera ahead of the rear axle, cm')
    parser.add_argument('--drop',type=float,default=.05,help='share of lost frames')
    parser.add_argument('--label',default='run')
    parser.add_argument('--source',type=Path,help='test the racecar package of another checkout')
    parser.add_argument('--json',type=Path)
    parser.add_argument('--trace',type=Path,help='folder for the driven paths')
    args=parser.parse_args()
    if not (args.photos/'tracks.json').is_file(): parser.error(f'Missing {args.photos/"tracks.json"} (private track photos)')
    if args.trace: args.trace.mkdir(parents=True,exist_ok=True)
    common={k:getattr(args,k) for k in ('laps','ccw','start','throttle','delay','per_byte','wobble','slowdown','fixed_loss','axle','drop','label')}
    common|={'photos':str(args.photos),'trace':str(args.trace) if args.trace else None,
             'source':str(args.source) if args.source else None,'steering':[int(v) for v in args.steering.split(',')]}
    cases=[dict(common,track=t,speed=v,seed=s) for t,v,s in itertools.product(args.track,args.speed,args.seed)]
    with ProcessPoolExecutor(min(7,len(cases)),initializer=use_source,initargs=(common['source'],)) as pool: results=list(pool.map(run,cases))
    for r in results:
        print(f"{r['label']:10s} track {r['track']} {'CCW' if r['ccw'] else 'CW '} limit {r['throttle']} seed {r['seed']}: {r['outcome']:12s} "
              f"laps {r['laps_done']:.2f} in {r['seconds']:5.1f} s ({r['cm_s']:4.1f} cm/s), car edge to line {r['margin_cm']:+.1f} cm at {r['margin_at_cm']}, "
              f"full steering {r['full_steering_s']} s, ended at {r['end_at_cm']}")
    if args.json: args.json.write_text(json.dumps(results,indent=2),encoding='utf-8')
