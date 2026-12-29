"""Closed-loop laps in camera pictures rendered from photos of the real tracks.

The same perception and controller as on the car drive a simulated car. Camera
geometry, delay and steering come from the owner's recordings; the true position is
used only for scoring. This is a simulation: it does not prove a physical lap.

Photos are private: local/track_photos/tracks.json holds, per track, the photo, the
four canvas corners (top-left, clockwise) and the size in cm.

Usage: simulate_photo_track.py [--track 1 2] [--speed 7 15 22 30] [--laps 1] ...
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
CAMERA_AHEAD_CM=6.                         # Ahead of the rear axle; assumed.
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


def run(case):
    cv2.setNumThreads(1)
    from racecar.control.floor import FloorController
    from racecar.perception.vision import RoadPerception
    track=Track(Path(case['photos']),case['track'],not case['ccw']);rng=np.random.default_rng(case['seed'])
    count=len(track.path);last=track.start();heading=float(np.arctan2(*track.direction[last][::-1]))
    position=track.path[last]-CAMERA_AHEAD_CM*track.direction[last]
    vision,controller=RoadPerception(),FloorController();commands=[];steering=case['straight'];states={}
    progress=distance=0.;margins=[];outcome='time-limit';started=None
    for frame in range(int((track.length*case['laps']/case['speed']*2.2+6)/DT)):
        t=frame*DT;view=np.array([np.cos(heading),np.sin(heading)])
        picture=track.picture(position+CAMERA_AHEAD_CM*view,heading,rng)
        if rng.random()>=case['drop']:
            seen=vision.process(picture,frame,t);plan=controller.plan(seen,int((t+1)*1e9)+35_000_000)
            commands.append((t,plan.command.steering,plan.command.throttle));states[seen.state]=states.get(seen.state,0)+1
            if t>1 and plan.reason=='track-lost': outcome='track-lost';break
        for part in range(4):
            due=[c for c in commands[-25:] if c[0]<=t+part*DT/4-case['delay']];_,turn,throttle=due[-1] if due else (0,0.,0.)
            steering+=(turn-steering)*min(1,DT/4/.08);request=steering-case['straight']
            curvature=request*(case['right'] if request>0 else case['left'])
            step=case['speed']*throttle**2*float(np.clip(rng.normal(1,.25),.4,1.6))*DT/4  # Uneven, as recorded.
            heading+=curvature*step;position=position+step*np.array([np.cos(heading),np.sin(heading)]);distance+=step
        body=position+CAMERA_AHEAD_CM/2*np.array([np.cos(heading),np.sin(heading)])
        nearest=int(np.argmin(((track.path-body)**2).sum(axis=1)));moved=(nearest-last+count//2)%count-count//2
        if abs(moved)<count//5: progress+=moved/count;last=nearest
        x,y=np.clip(np.int32(body*PX),0,(track.floor.shape[1]-1,track.floor.shape[0]-1))
        margins.append(min(e[y,x] for e in track.edges)*(1 if track.lane[y,x] else -1))
        if started is None and distance>1: started=t
        if margins[-1]<-3: outcome='off-track';break
        if progress>=case['laps']: outcome='FINISHED';break
    seconds=max(DT,t-(started or 0))
    return {**case,'outcome':outcome,'laps_done':round(progress,2),'seconds':round(seconds,1),'cm_s':round(distance/seconds,1),
            'smallest_margin_cm':round(float(min(margins)),1),'states':states}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--photos',type=Path,default=ROOT/'local/track_photos')
    parser.add_argument('--track',type=int,nargs='+',default=[1])
    parser.add_argument('--speed',type=float,nargs='+',default=[7.,15.,22.,30.],help='cm/s at full throttle')
    parser.add_argument('--seed',type=int,nargs='+',default=[1])
    parser.add_argument('--laps',type=int,default=1)
    parser.add_argument('--ccw',action='store_true')
    parser.add_argument('--delay',type=float,default=.28,help='seconds from picture to visible effect')
    parser.add_argument('--straight',type=float,default=-.33,help='request at which the car drives straight')
    parser.add_argument('--right',type=float,default=.060,help='curvature (1/cm) per unit request')
    parser.add_argument('--left',type=float,default=.050)
    parser.add_argument('--drop',type=float,default=0.,help='share of lost frames')
    parser.add_argument('--json',type=Path)
    args=parser.parse_args()
    if not (args.photos/'tracks.json').is_file(): parser.error(f'Missing {args.photos/"tracks.json"} (private track photos)')
    common={k:getattr(args,k) for k in ('laps','ccw','delay','straight','right','left','drop')}|{'photos':str(args.photos)}
    cases=[dict(common,track=t,speed=v,seed=s) for t,v,s in itertools.product(args.track,args.speed,args.seed)]
    with ProcessPoolExecutor(min(7,len(cases))) as pool: results=list(pool.map(run,cases))
    for r in results:
        print(f"track {r['track']} {'CCW' if r['ccw'] else 'CW '} {r['speed']:4.0f} cm/s seed {r['seed']}: {r['outcome']:10s} "
              f"laps {r['laps_done']:.2f} in {r['seconds']:5.1f} s, smallest margin {r['smallest_margin_cm']:+.1f} cm {r['states']}")
    if args.json: args.json.write_text(json.dumps(results,indent=2),encoding='utf-8')
