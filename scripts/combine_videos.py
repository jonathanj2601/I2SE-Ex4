"""One synchronized real-speed video: phone view beside the car's own view.

Usage: combine_videos.py SESSION PHONE_VIDEO [--out FILE] [--pov original]
The two clocks are aligned by the speed of the car, seen by the phone and measured
from the floor in the car's camera. If that is unclear nothing is guessed: give the
moment the car starts to move in each video with --phone-start and --pov-start.
"""
import argparse
from fractions import Fraction
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
import av
import cv2
import numpy as np
from racecar import phone

RATE=50  # Samples per second of the speed curves.


def pov_speed(path):
    """Car speed (cm/s) from its own camera."""
    from racecar.perception.motion import FloorMotion
    motion=FloorMotion();times,values=[],[]
    for t,picture in phone.frames(path):
        gray=cv2.cvtColor(cv2.resize(picture,(640,360),interpolation=cv2.INTER_AREA),cv2.COLOR_BGR2GRAY)
        moved=motion.update(gray,0,t)
        if moved and moved.reliable: times.append(t-moved.dt_s/2);values.append(max(0.,moved.forward_cm/moved.dt_s))
    return np.array(times),np.array(values)


def phone_speed(path,size):
    """Car speed seen by the phone; pixels per second if the canvas is not found."""
    scene=phone.empty_scene(path);corners=phone.find_canvas(scene,size)
    if corners is None:
        h,w=scene.shape[:2];corners,size=[(0,0),(w,0),(w,h),(0,h)],(160.,160.*h/w)
    track=phone.follow(path,corners,size,scene)
    return track.time,phone.speeds(track)


def _curve(times,values,length):
    curve=np.interp(np.arange(0,length,1/RATE),times,values,left=0.,right=0.)
    curve=np.convolve(curve,np.ones(11)/11,'same')
    return np.minimum(curve,np.percentile(curve,98))


def align(phone_curve,pov_curve,shortest_s=2.):
    """Seconds to add to POV time to get phone time, the match and its margin."""
    a=_curve(*phone_curve,phone_curve[0][-1]+1);b=_curve(*pov_curve,pov_curve[0][-1]+1)
    lags=np.arange(-len(b)+1,len(a));scores=np.full(len(lags),-1.)
    for i,lag in enumerate(lags):
        x,y=a[max(0,lag):lag+len(b)],b[max(0,-lag):max(0,-lag)+len(a)-max(0,lag)]
        n=min(len(x),len(y))
        if n<shortest_s*RATE: continue
        x,y=x[:n],y[:n]
        # The match must explain nearly all the driving seen by both cameras.
        covered=min(x.sum()/max(1e-6,a.sum()),y.sum()/max(1e-6,b.sum()))
        if x.std()>1e-6 and y.std()>1e-6: scores[i]=np.corrcoef(x,y)[0,1]*covered
    best=int(np.argmax(scores));far=np.abs(lags-lags[best])>.6*RATE
    return lags[best]/RATE,float(scores[best]),float(scores[best]-scores[far].max(initial=-1.))


class Reader:
    """The picture that was on screen at a given time."""
    def __init__(self,path): self.source=phone.frames(path);self.now=self.next=next(self.source);self.ended=False
    def at(self,t):
        while self.next is not None and self.next[0]<=t: self.now,self.next=self.next,next(self.source,None)
        self.ended=self.next is None and t>self.now[0]+.2
        return self.now[1]


def combine(phone_path,pov_path,offset,out,*,start,end,fps=30,height=720):
    """`start` and `end` are phone seconds; nothing is slowed down or sped up."""
    left,right=Reader(phone_path),Reader(pov_path)
    shapes=[r.now[1].shape for r in (left,right)];widths=[s[1]*height/s[0] for s in shapes]
    scale=min(1.,1920/sum(widths));height=int(height*scale)//2*2;widths=[int(w*scale)//2*2 for w in widths]
    count=0
    with av.open(str(out),'w') as output:
        stream=output.add_stream('libx264',rate=fps);stream.codec_context.width,stream.codec_context.height=sum(widths),height
        stream.codec_context.pix_fmt='yuv420p';stream.codec_context.options={'crf':'18','preset':'medium'}
        while (t:=start+count/fps)<=end:
            views=[left.at(t),right.at(t-offset)]
            if left.ended or right.ended: break
            row=np.hstack([cv2.resize(v,(w,height),interpolation=cv2.INTER_AREA) for v,w in zip(views,widths)])
            cv2.putText(row,f'{count/fps:5.1f} s',(12,height-14),cv2.FONT_HERSHEY_SIMPLEX,.8,(0,0,0),5)
            cv2.putText(row,f'{count/fps:5.1f} s',(12,height-14),cv2.FONT_HERSHEY_SIMPLEX,.8,(255,255,255),2)
            frame=av.VideoFrame.from_ndarray(row,format='bgr24');frame.pts=count;frame.time_base=Fraction(1,fps)
            for packet in stream.encode(frame): output.mux(packet)
            count+=1
        for packet in stream.encode(): output.mux(packet)
    return count/fps


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('session',type=Path,help='recording folder of the run, or a video file')
    parser.add_argument('phone',type=Path)
    parser.add_argument('--pov',choices=['overlay','original'],default='overlay')
    parser.add_argument('--out',type=Path)
    parser.add_argument('--phone-start',type=float,help='second in the phone video at which the car starts to move')
    parser.add_argument('--pov-start',type=float,help='second in the POV video at which the car starts to move')
    parser.add_argument('--canvas',default='160x60')
    args=parser.parse_args()
    folder=args.session.is_dir();pov=args.session/f'{args.pov}.mp4' if folder else args.session
    original=args.session/'original.mp4' if folder else args.session
    for path in (pov,original,args.phone):
        if not path.is_file(): parser.error(f'Not found: {path}')
    if (args.phone_start is None)!=(args.pov_start is None): parser.error('Give both --phone-start and --pov-start')
    if args.phone_start is not None:
        offset,moving=args.phone_start-args.pov_start,(args.phone_start,args.phone_start+3600);how='manual'
    else:
        seen=phone_speed(args.phone,tuple(float(v) for v in args.canvas.split('x')));own=pov_speed(original)
        offset,score,margin=align(seen,own)
        print(f'Match {score:.2f}, margin over any other alignment {margin:.2f}, POV + {offset:.2f} s = phone time')
        if score<.6 or margin<.05:
            raise SystemExit('The match is not clear enough. Nothing was written; use --phone-start and --pov-start.')
        active=own[0][own[1]>1.5]+offset;moving=(float(active[0]),float(active[-1]));how=f'speed match {score:.2f}'
    out=args.out or ROOT/'reports/final'/f'{args.session.stem}_combined.mp4'
    out.parent.mkdir(parents=True,exist_ok=True)
    seconds=combine(args.phone,pov,offset,out,start=max(0.,offset,moving[0]-2),end=moving[1]+2)
    out.with_suffix('.json').write_text(json.dumps({'phone':str(args.phone),'pov':str(pov),'pov_plus_s':offset,
        'alignment':how,'seconds':seconds,'speed':'real time; no frame is stretched'},indent=2),encoding='utf-8')
    print(f'Written: {out} ({seconds:.1f} s, real speed). Watch it once and check that both views move together.')
