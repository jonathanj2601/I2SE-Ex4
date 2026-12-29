"""How far the car really moved, measured from the floor in front of it.

The floor strip is flattened to a top view and consecutive frames are matched. This
is the car's only speed sensor; it works on any visible texture or marking and does
not need the lane to be recognized. Distances use the measured camera height.
"""
from dataclasses import dataclass

import cv2
import numpy as np

from .ground import DEFAULT_HORIZON,FOCAL,_distances

CAMERA_HEIGHT_CM=3.35   # From the known lane width and dash pitch of the owner's tracks.
AXLE_BEHIND_CAMERA_CM=6.
NEAR_CM,FAR_CM,SIDE_CM,SCALE=7.,21.,7.,6  # Strip limits; pixels per centimeter.


@dataclass(frozen=True)
class Motion:
    forward_cm: float
    yaw_rad: float      # Positive: turned right.
    dt_s: float
    reliable: bool


def moved(points,forward,yaw):
    """Floor points (cm, from the rear axle) seen after the car travels an arc."""
    k=yaw/forward if abs(forward)>1e-6 else 0.
    x,z=((1-np.cos(yaw))/k,np.sin(yaw)/k) if abs(k)>1e-6 else (0.,forward)
    p=points-(x,z);c,s=np.cos(yaw),np.sin(yaw)
    return np.column_stack((p[:,0]*c-p[:,1]*s,p[:,0]*s+p[:,1]*c))


class RoadMemory:
    """The last road that was really measured, carried along by measured motion.

    A few dashes exactly where that road must be confirm it when a tight corner
    leaves too little in view for a full lane check. Each confirmation needs fresh
    ink, and it ends after a short distance without a full measurement.
    """
    LIMIT_CM=15.
    BLIND_S=.30  # A single unreliable motion estimate must not erase the road.

    def __init__(self): self.reset()

    def reset(self): self.path=self.rate=None;self.passed=np.zeros((0,2));self.travelled=self.half_cm=self.blind_s=0.

    def advance(self,motion):
        if motion is None: return
        if motion.reliable:
            forward,yaw=max(0.,motion.forward_cm),motion.yaw_rad
            self.rate=(forward/motion.dt_s,yaw/motion.dt_s);self.blind_s=0.
        else:
            # Coast briefly at the last measured speed and turn. Fresh dashes must
            # still lie on the road that is carried along this way.
            self.blind_s+=motion.dt_s
            if self.rate is None or self.blind_s>self.BLIND_S: self.reset();return
            forward,yaw=(v*motion.dt_s for v in self.rate)
        if self.path is None: return
        self.path=moved(self.path,forward,yaw);self.travelled+=forward
        if len(self.passed): self.passed=moved(self.passed,forward,yaw)
        if self.travelled>self.LIMIT_CM: self.reset()

    def remember(self,path,half_cm):
        path=np.asarray(path,float)
        if self.path is not None and len(path)>1:
            # Dashes now under the car show where it is in the lane. Guessing that from
            # the nearest visible dash is up to .4 half lanes wrong inside a turn.
            old=np.vstack((self.passed,self.path));ahead=path[1]-path[0]
            behind=(old-path[0])@(ahead/max(1e-9,np.linalg.norm(ahead)))
            self.passed=old[(behind<-1.)&(behind>-25.)]
        self.path=path;self.travelled=self.blind_s=0.;self.half_cm=half_cm

    def nearby(self,points):
        """Indices of floor points (any order) that lie on the remembered road."""
        return np.flatnonzero(_distances(np.asarray(points,float),self.path)[0]<.30*self.half_cm)

    def offset(self,dashes,edges=(),trail=False):
        """Sideways distance of the dashes (near to far) from the remembered road.

        None unless they confirm it: the nearest dash and at least half of all must
        lie on it. A single dash also needs a lane edge at a plausible distance.
        With `trail`, the dashes already passed help to place the car in the lane.
        """
        if self.path is None or len(dashes)==0: return None
        gap,side=_distances(np.asarray(dashes,float),self.path);on=gap<.30*self.half_cm
        if not on[0] or on.mean()<.5: return None
        if on.sum()<2:
            distances=[_distances(np.asarray(e,float),self.path)[0] for e in edges if len(e)>=3]
            if not any(.6*self.half_cm<np.median(d)<1.7*self.half_cm for d in distances): return None
        offset=float(np.median((gap*side)[on]))
        # This is weaker evidence, so the car must also be well inside the lane.
        # Continue the road back to the car to tell. The passed dashes know better in
        # a turn, but they rest on measured motion alone, so they never decide alone.
        car=self._car(self.path)-offset
        if trail and len(self.passed) and abs(car)<.95*self.half_cm:
            car=self._car(np.vstack((self.passed,self.path)))-offset
        return offset if abs(car)<.75*self.half_cm else None

    @staticmethod
    def _car(road):
        start,direction=road[0],road[1]-road[0]
        back=start-direction/max(1e-9,np.linalg.norm(direction))*20
        away,where=_distances(np.array([[0.,AXLE_BEHIND_CAMERA_CM]]),np.vstack((back,road)))
        return float(away[0]*where[0])


class FloorMotion:
    def __init__(self): self.size=None;self.reset()

    def reset(self): self.previous=self.time=None;self.last=(0.,0.)

    def _prepare(self,w,h):
        z,x=np.mgrid[NEAR_CM:FAR_CM:1/SCALE,-SIDE_CM:SIDE_CM:1/SCALE].astype(np.float32)
        focal=FOCAL*w
        self.maps=(w/2+x*focal/z,DEFAULT_HORIZON*h+focal*CAMERA_HEIGHT_CM/z)
        self.x,self.z=x,z+AXLE_BEHIND_CAMERA_CM;self.size=(w,h)

    def _warp(self,view,forward,yaw):
        """Where each previous floor point is now, turning about the rear axle."""
        x=self.x-yaw*self.z;z=self.z+yaw*self.x-forward
        return cv2.remap(view,(x+SIDE_CM)*SCALE,(z-AXLE_BEHIND_CAMERA_CM-NEAR_CM)*SCALE,cv2.INTER_LINEAR,
                         borderMode=cv2.BORDER_CONSTANT,borderValue=float('nan'))

    @staticmethod
    def _error(difference):
        seen=np.isfinite(difference)
        return float(np.minimum(np.abs(difference[seen]),25).mean()) if seen.mean()>.4 else np.inf

    def update(self,gray,top,now):
        """`gray` holds the working frame from row `top` down."""
        h,w=gray.shape[0]+top,gray.shape[1]
        if self.size!=(w,h): self._prepare(w,h);self.reset()
        view=cv2.remap(gray,self.maps[0],self.maps[1]-top,cv2.INTER_LINEAR).astype(np.float32)
        view=cv2.GaussianBlur(view,(0,0),1.2)
        previous,before=self.previous,self.time
        self.previous,self.time=view,now
        if previous is None or not 0<now-before<=.25: self.last=(0.,0.);return None
        dt=now-before
        # Start from the most plausible of a few travel distances, then refine.
        starts=[self.last,(0.,0.)]+[(f,self.last[1]) for f in (.3,.6,.9,1.2,1.5)]
        errors=[self._error(self._warp(view,*s)-previous) for s in starts]
        forward,yaw=starts[int(np.argmin(errors))]
        gx,gz=cv2.Sobel(previous,cv2.CV_32F,1,0,scale=SCALE/8),cv2.Sobel(previous,cv2.CV_32F,0,1,scale=SCALE/8)
        # Brightness change per unit of travel and of turning, and exposure drift.
        jacobian=np.stack((-gz,gz*self.x-gx*self.z,np.ones_like(gx)),axis=-1).reshape(-1,3)
        normal=np.eye(3)
        for _ in range(6):
            residual=(self._warp(view,forward,yaw)-previous).ravel()
            good=np.isfinite(residual);weight=good/np.maximum(1,np.abs(np.where(good,residual,0))/6)
            weighted=jacobian*weight[:,None];normal=weighted.T@jacobian
            step=np.linalg.solve(normal+np.diag((1e-3,1e-3,1e-3)),weighted.T@np.where(good,residual,0))
            forward-=float(step[0]);yaw-=float(step[1])
            if abs(step[0])<.002 and abs(step[1])<2e-4: break
        remaining=self._error(self._warp(view,forward,yaw)-previous)
        still=errors[1]
        # Both directions must be visible in the picture: a bare floor, or only a
        # line parallel to the travel, cannot measure forward motion.
        spread=np.linalg.inv(normal+np.eye(3)*1e-6)*(1+remaining)**2
        reliable=(spread[0,0]<.05**2 and spread[1,1]<.01**2 and remaining<=still+.05 and
                  -.15<forward<100*dt and abs(yaw)<.02+.2*abs(forward))
        self.last=(forward,yaw) if reliable else (0.,0.)
        return Motion(float(forward),float(yaw),float(dt),bool(reliable))
