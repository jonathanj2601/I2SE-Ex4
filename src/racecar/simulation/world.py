"""Original procedural tracks and planar FPV camera, calibrated in metric units."""
from collections import deque
from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass(frozen=True)
class SimConfig:
    layout: str = "oval"
    style: str = "white"
    seed: int = 1
    lane_width: float = .28
    wheelbase: float = .08
    car_length: float = .10
    car_width: float = .05
    max_steering: float = .48
    max_speed: float = .8
    steering_lag: float = .08
    command_delay: float = .05
    camera_delay: float = .05
    camera_height: float = .06
    camera_pitch: float = .04
    camera_fov: float = 105
    width: int = 640
    height: int = 360
    stress: bool = False

    def __post_init__(self):
        if self.layout not in {"oval","hairpin","serpentine"} or self.style not in {"white","pink","dark"}:
            raise ValueError("Unknown layout or style")
        if min(self.lane_width,self.wheelbase,self.max_speed,self.camera_height)<=0:
            raise ValueError("Physical dimensions must be positive")
        if min(self.command_delay,self.camera_delay)<0 or not 20<self.camera_fov<160:
            raise ValueError("Invalid latency or field of view")


def make_track(layout,seed=1):
    if layout=="oval":
        t=np.linspace(0,2*np.pi,400,endpoint=False)
        return np.column_stack((1.10*np.cos(t),.70*np.sin(t)))
    if layout=="hairpin":
        control=np.array([[-1.2,-.7],[1.2,-.7],[1.2,.7],[.4,.7],[.4,-.05],[-.4,-.05],[-.4,.7],[-1.2,.7]])
    elif layout=="serpentine":
        control=np.array([[-1.3,-.8],[1.3,-.8],[1.3,.8],[.45,.8],[.30,.0],[-.30,.0],[-.45,.8],[-1.3,.8]])
    else: raise ValueError(layout)
    rng=np.random.default_rng(seed)
    control=control+rng.normal(0,.012,control.shape)
    points=[]
    for i in range(len(control)):
        p0,p1,p2,p3=[control[j%len(control)] for j in [i-1,i,i+1,i+2]]
        for t in np.linspace(0,1,60,endpoint=False):
            points.append(.5*((2*p1)+(-p0+p2)*t+(2*p0-5*p1+4*p2-p3)*t*t+(-p0+3*p1-3*p2+p3)*t*t*t))
    return np.array(points)


class TrackWorld:
    def __init__(self, config=None):
        self.config=config or SimConfig()
        cfg=self.config
        self.path=make_track(cfg.layout,cfg.seed)
        self.next=np.roll(self.path,-1,axis=0)
        self.vectors=self.next-self.path
        self.lengths=np.linalg.norm(self.vectors,axis=1)
        self.cumulative=np.r_[0,np.cumsum(self.lengths)]
        self.length=float(self.cumulative[-1])
        self.ppm=400
        self.origin=self.path.min(axis=0)-.5
        extent=self.path.max(axis=0)-self.origin+.5
        self.texture=np.empty((math.ceil(extent[1]*self.ppm),math.ceil(extent[0]*self.ppm),3),np.uint8)
        background={"white":(230,232,232),"pink":(175,145,240),"dark":(80,125,105)}[cfg.style]
        self.texture[:]=background
        self.road_mask=np.zeros(self.texture.shape[:2],np.uint8)
        cv2.polylines(self.road_mask,[self.pixels(self.path)],True,255,round(cfg.lane_width*self.ppm),cv2.LINE_AA)
        if cfg.style=="dark":
            self.texture[self.road_mask>100]=(28,30,34)
        ink=(235,235,235) if cfg.style=="dark" else (12,12,12)
        tangent=np.roll(self.path,-1,axis=0)-np.roll(self.path,1,axis=0)
        tangent/=np.linalg.norm(tangent,axis=1)[:,None]
        normal=np.column_stack((-tangent[:,1],tangent[:,0]))
        for sign in (-1,1):
            edge=self.path+sign*normal*(cfg.lane_width/2)
            cv2.polylines(self.texture,[self.pixels(edge)],True,ink,3,cv2.LINE_AA)
            if cfg.style=="dark":
                for i in range(len(edge)-1):
                    if int(self.cumulative[i]/.055)%2==0:
                        cv2.line(self.texture,tuple(self.pixels(edge[i:i+1])[0]),tuple(self.pixels(edge[i+1:i+2])[0]),(40,40,210),4)
        for i in range(len(self.path)-1):
            if self.cumulative[i]%.095<.045:
                cv2.line(self.texture,tuple(self.pixels(self.path[i:i+1])[0]),tuple(self.pixels(self.path[i+1:i+2])[0]),ink,4,cv2.LINE_AA)
        # Original distractors and folds are procedural, never copied reference pixels.
        if cfg.style=="dark":
            rng=np.random.default_rng(cfg.seed)
            for _ in range(40):
                x=int(rng.integers(0,self.texture.shape[1]));y=int(rng.integers(0,self.texture.shape[0]))
                if self.road_mask[y,x]==0: cv2.circle(self.texture,(x,y),8,(35,145,55),-1)
        if cfg.stress:
            for fraction in (.22,.62):
                index=min(len(self.path)-2,int(np.searchsorted(self.cumulative,fraction*self.length)))
                p,t,n=self.path[index],tangent[index],normal[index]
                for offset in (-.065,.065):
                    arrow=np.array([p-.025*t+(offset-.025)*n,p+.025*t+offset*n,p-.025*t+(offset+.025)*n])
                    cv2.polylines(self.texture,[self.pixels(arrow)],False,(105,105,105),3,cv2.LINE_AA)
            index=int(len(self.path)*.8);p,t,n=self.path[index],tangent[index],normal[index]
            square=cfg.lane_width/8
            for row in range(2):
                for column in range(8):
                    a=p+(row-1)*square*t+(column-4)*square*n
                    polygon=np.array([a,a+square*t,a+square*(t+n),a+square*n])
                    cv2.fillConvexPoly(self.texture,self.pixels(polygon),(235,235,235) if (row+column)%2 else (12,12,12))
            for fraction in (.35,.58):
                yy=round(fraction*self.texture.shape[0])
                self.texture[max(0,yy-2):yy+2]=(self.texture[max(0,yy-2):yy+2].astype(float)*.65).astype(np.uint8)
            illumination=np.linspace(.65,1.12,self.texture.shape[1])[None,:,None]
            self.texture=np.clip(self.texture*illumination,0,255).astype(np.uint8)
        self._camera_rays()
        self.reset()

    def pixels(self,world):
        return np.rint((world-self.origin)*self.ppm).astype(np.int32)

    def _camera_rays(self):
        cfg=self.config
        self.fx=cfg.width/(2*math.tan(math.radians(cfg.camera_fov)/2))
        self.fy=self.fx
        self.cx,self.cy=cfg.width/2,cfg.height/2
        u,v=np.meshgrid(np.arange(cfg.width),np.arange(cfg.height))
        r=(u-self.cx)/self.fx; d=(v-self.cy)/self.fy
        s,c=math.sin(cfg.camera_pitch),math.cos(cfg.camera_pitch)
        denominator=s+c*d
        self.visible=denominator>.001
        safe=np.where(self.visible,denominator,1)
        self.forward=(cfg.camera_height*(c-s*d)/safe).astype(np.float32)
        self.right=(cfg.camera_height*r/safe).astype(np.float32)
        self.visible &= (self.forward>0)&(self.forward<4)

    def camera_calibration(self):
        cfg=self.config; s,c=math.sin(cfg.camera_pitch),math.cos(cfg.camera_pitch)
        return np.array([[0,-cfg.camera_height*s*cfg.height/self.fy,cfg.camera_height*(c+s*self.cy/self.fy)],
                         [cfg.camera_height*cfg.width/self.fx,0,-cfg.camera_height*self.cx/self.fx],
                         [0,c*cfg.height/self.fy,s-c*self.cy/self.fy]])

    def reset(self, lateral_offset=0., heading_offset=0.):
        tangent=self.vectors[0]/self.lengths[0]
        normal=np.array([-tangent[1],tangent[0]])
        self.position=self.path[0].copy()+normal*lateral_offset
        self.yaw=math.atan2(tangent[1],tangent[0])+heading_offset
        self.speed=self.steering=self.time=0.
        self.pending=deque()
        self.camera_queue=deque()
        self.applied=(0.,0.)
        self.progress=self.previous_s=0.
        self.laps=self.off_track_events=0
        self.valid_laps=0
        self.lap_times_s=[]
        self.last_lap_time=0.
        self.current_lap_invalid=False
        self.off_track=False
        self.trajectory=[self.position.copy()]

    def camera(self):
        c,s=math.cos(self.yaw),math.sin(self.yaw)
        x=self.position[0]+c*self.forward-s*self.right
        y=self.position[1]+s*self.forward+c*self.right
        mx=((x-self.origin[0])*self.ppm).astype(np.float32)
        my=((y-self.origin[1])*self.ppm).astype(np.float32)
        frame=cv2.remap(self.texture,mx,my,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT,borderValue=(95,95,95))
        frame[~self.visible]=(100,105,110)
        self.camera_queue.append((self.time,frame))
        while len(self.camera_queue)>1 and self.camera_queue[1][0]<=self.time-self.config.camera_delay:
            self.camera_queue.popleft()
        return self.camera_queue[0][1].copy()

    def _nearest(self,point):
        t=np.clip(np.sum((point-self.path)*self.vectors,axis=1)/(self.lengths**2),0,1)
        projected=self.path+t[:,None]*self.vectors
        distances=np.linalg.norm(point-projected,axis=1)
        index=int(np.argmin(distances))
        return float(distances[index]),float(self.cumulative[index]+t[index]*self.lengths[index])

    def step(self,steering,throttle,dt=.05):
        if not all(math.isfinite(v) for v in (steering,throttle,dt)) or dt<=0:
            raise ValueError("Finite positive timestep and controls required")
        cfg=self.config
        self.pending.append((self.time+cfg.command_delay,float(np.clip(steering,-1,1)),float(np.clip(throttle,0,1))))
        steps=max(1,math.ceil(dt/.01));small=dt/steps
        for _ in range(steps):
            while self.pending and self.pending[0][0]<=self.time+1e-9:
                _,a,b=self.pending.popleft();self.applied=(a,b)
            target,gas=self.applied
            self.steering+=(target*cfg.max_steering-self.steering)*min(1,small/max(.001,cfg.steering_lag))
            acceleration=float(np.clip((gas*cfg.max_speed-self.speed)/.25,-1.2,1.0))
            self.speed=max(0,self.speed+acceleration*small)
            self.yaw+=self.speed/cfg.wheelbase*math.tan(self.steering)*small
            self.position+=self.speed*np.array([math.cos(self.yaw),math.sin(self.yaw)])*small
            self.time+=small
        distance,s=self._nearest(self.position)
        delta=(s-self.previous_s+self.length/2)%self.length-self.length/2
        if abs(delta)<self.speed*dt*3+.03:
            self.progress+=max(-.01,delta)
        self.previous_s=s
        c,ss=math.cos(self.yaw),math.sin(self.yaw)
        corners=[self.position+np.array([c*x-ss*y,ss*x+c*y])
                 for x in (-cfg.car_length/2,cfg.car_length/2) for y in (-cfg.car_width/2,cfg.car_width/2)]
        footprint=self.pixels(np.array(corners))[[0,1,3,2]]
        x,y,w,h=cv2.boundingRect(footprint)
        outside=x<0 or y<0 or x+w>self.road_mask.shape[1] or y+h>self.road_mask.shape[0]
        if not outside:
            mask=np.zeros((h,w),np.uint8)
            cv2.fillConvexPoly(mask,footprint-np.array([x,y]),1)
            outside=bool(np.any((mask>0)&(self.road_mask[y:y+h,x:x+w]<128)))
        if outside and not self.off_track: self.off_track_events+=1
        self.off_track=outside
        self.current_lap_invalid|=outside
        completed=max(self.laps,int(self.progress/self.length))
        if completed>self.laps:
            lap_time=self.time-self.last_lap_time
            if not self.current_lap_invalid:
                self.valid_laps+=1;self.lap_times_s.append(lap_time)
            self.laps=completed;self.last_lap_time=self.time
            self.current_lap_invalid=outside
        self.trajectory.append(self.position.copy())

    def evaluation(self):
        distance,_=self._nearest(self.position)
        return {'time_s':self.time,'laps':self.laps,'valid_laps':self.valid_laps,'off_track':self.off_track,
                'off_track_events':self.off_track_events,'center_error_m':distance,
                'progress_m':self.progress,'track_length_m':self.length,'speed_m_s':self.speed}

    def overview(self):
        view=self.texture.copy()
        if len(self.trajectory)>1:
            cv2.polylines(view,[self.pixels(np.array(self.trajectory))],False,(220,110,0),2)
        car=self.pixels(self.position[None,:])[0]
        cv2.circle(view,tuple(car),8,(200,50,150),-1)
        return view
