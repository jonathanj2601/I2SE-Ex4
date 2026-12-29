"""Lane following on the ground plane for the uncalibrated car.

The detected dashes are placed on the floor (cm from the rear axle), so a sideways
offset or a diagonal straight is a straight line, not a curve. The car's position is
predicted to the moment a new command takes effect, using its measured motion.
"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np

from ..models import DriveCommand
from ..perception.ground import DEFAULT_HORIZON,FOCAL
from ..perception.motion import AXLE_BEHIND_CAMERA_CM,CAMERA_HEIGHT_CM,moved
from .predictive import ControlPlan


@dataclass(frozen=True)
class FloorConfig:
    max_throttle: float = 1.
    confidence_min: float = .58
    command_ttl_s: float = .15
    # Recordings 2338-2344: command sent -> motion visible in a received frame is
    # 0.20-0.26 s, plus about 0.05 s for processing and the 20 Hz sender.
    delay_s: float = .28
    # Path curvature (1/cm) at full request, and the request that drives straight.
    # Starting values only; both are refined from measured motion within limits.
    full_curvature: float = .055
    straight_request: float = 0.
    lookahead_cm: float = 13.
    lookahead_s: float = .20
    steering_rate: float = 6.
    start_rate: float = 2.          # Throttle per second when starting from rest.
    recovery_rate: float = 6.       # Back to the throttle held before a short loss.
    corner_accel_cms2: float = 60.
    # Short loss: see `loss_progress`.
    loss_time_s: float = .80
    loss_distance_cm: float = 14.   # Floor motion measured during the loss.
    blind_distance_cm: float = 8.   # Floor motion not measured.

    def __post_init__(self):
        if any(not math.isfinite(v) for v in vars(self).values()): raise ValueError('Controller parameters must be finite')
        if not 0<self.max_throttle<=1 or not 0<=self.confidence_min<=1: raise ValueError('Invalid throttle or confidence limit')
        if not 0<self.loss_time_s<=1 or not 0<self.blind_distance_cm<=self.loss_distance_cm<=15: raise ValueError('A tolerated loss must stay short')
        if not abs(self.straight_request)<=.6 or min(self.command_ttl_s,self.full_curvature,self.lookahead_cm,
                self.steering_rate,self.start_rate,self.recovery_rate,self.corner_accel_cms2)<=0 or not 0<=self.delay_s<=.6:
            raise ValueError('Invalid controller parameters')


class SteeringModel:
    """Learns curvature = gain*(request-straight) from measured motion, bounded."""
    def __init__(self,config):
        self.start=np.array([config.full_curvature,-config.full_curvature*config.straight_request])
        self.reset()

    def reset(self):
        # Prior: gain within about .015/cm and straight request within about .4.
        self.information=np.diag((1/.015**2,1/.022**2));self.vector=self.information@self.start

    def observe(self,request,forward_cm,yaw_rad):
        row=np.array([request,1.])*forward_cm;noise=.004+.10*abs(yaw_rad)
        keep=math.exp(-forward_cm/80.)
        prior=np.diag((1/.015**2,1/.022**2))
        self.information=keep*self.information+(1-keep)*prior+np.outer(row,row)/noise**2
        self.vector=keep*self.vector+(1-keep)*prior@self.start+row*yaw_rad/noise**2

    @property
    def gain(self): return float(np.clip(np.linalg.solve(self.information,self.vector)[0],.03,.11))

    @property
    def straight(self):
        return float(np.clip(-np.linalg.solve(self.information,self.vector)[1]/self.gain,-.6,.6))

    def curvature(self,request): return self.gain*(request-self.straight)


class FloorController:
    homography=None  # Same interface as PredictiveController in the camera loop.

    def __init__(self,config=None):
        self.config=config or FloorConfig();self.steering=SteeringModel(self.config);self.reset()

    def reset(self):
        self.steering.reset()
        self.path=None;self.speed=0.;self.sent=deque(maxlen=40)
        self.previous=None;self.good_ns=None;self.lost_cm=0.;self.held=0.;self.failed=False;self.motion_measured=False

    @property
    def loss_limit_s(self): return self.config.loss_time_s

    def forget_commands(self):
        """Commands planned so far were not transmitted (countdown or preview)."""
        self.previous=None;self.sent.clear();self.failed=False

    def _request_at(self,time_ns):
        for stamp,steering,_ in reversed(self.sent):
            if stamp<=time_ns: return steering
        return None

    def _measure(self,motion,now_ns):
        """Update speed, steering response and the remembered path from real motion."""
        if not motion:
            if self.path is not None and self.good_ns is not None: self.motion_measured=False
            return self.speed*.04
        travelled=self.speed*motion['dt_s']
        if not motion['reliable']: self.motion_measured=False
        if motion['reliable']:
            measured=motion['forward_cm']/motion['dt_s']
            self.speed+=(max(0.,measured)-self.speed)*min(1.,motion['dt_s']/.12)
            travelled=max(0.,motion['forward_cm']);yaw=motion['yaw_rad']
            request=self._request_at(now_ns-int(self.config.delay_s*1e9))
            if request is not None and travelled>.03: self.steering.observe(request,travelled,yaw)
        else:
            request=self._request_at(now_ns-int(self.config.delay_s*1e9)) or 0.
            yaw=self.steering.curvature(request)*travelled
        if self.path is not None: self.path=moved(self.path,travelled,yaw)
        return travelled

    def _pending(self,now_ns):
        """Travel that already issued commands will still cause."""
        forward=yaw=0.;delay=int(self.config.delay_s*1e9)
        steps=7;ds=self.speed*self.config.delay_s/steps;x=z=0.
        for i in range(steps):
            request=self._request_at(now_ns-delay+int((i+.5)*delay/steps))
            if request is None: continue
            forward+=ds;yaw+=self.steering.curvature(request)*ds
        return forward,yaw

    def loss_progress(self,now_ns):
        """0 when the road is seen, 1 when the tolerated loss is used up.

        The car keeps following the last road it saw. The risk is drifting off it,
        and half a lane is 6.2 cm on Track 1. While the floor motion is measured, the
        position error is about a tenth of the distance: 1.4 cm after 14 cm. If it is
        not measured, a curvature error as large as the tightest corner (1/12 cm)
        drifts d*d/24: 2.7 cm after 8 cm. Both leave room for the car body.

        The distance includes what the car travels before a stop takes effect, so a
        faster car is allowed a shorter loss. The time limit covers a slow car.
        """
        cfg=self.config;stopping=self.speed*cfg.delay_s
        limit=cfg.loss_distance_cm if self.motion_measured else cfg.blind_distance_cm
        beyond=float(np.linalg.norm(self.path[-1]))-AXLE_BEHIND_CAMERA_CM
        if self.path[-1][1]<=0 or beyond<stopping: return 1.  # Never past the road it saw.
        return min(1.,max((self.lost_cm+stopping)/limit,(now_ns-self.good_ns)/1e9/cfg.loss_time_s))

    def _stop(self,now_ns,reason):
        neutral=DriveCommand.neutral(now_ns,int(self.config.command_ttl_s*1e9))
        self.previous=neutral;self.sent.append((now_ns,0.,0.))
        return ControlPlan(neutral,None,0.,'stopped',reason,model_speed_mps=self.speed/100)

    def plan(self,observation,now_ns):
        cfg=self.config
        if not isinstance(now_ns,int) or now_ns<0: raise ValueError('A nonnegative monotonic integer timestamp is required')
        dt=max(0.,min(.2,(now_ns-self.previous.created_ns)/1e9)) if self.previous else .04
        travelled=self._measure(observation.evidence.get('motion'),now_ns)
        horizon=observation.evidence.get('horizon') or DEFAULT_HORIZON
        path=np.asarray(observation.center,dtype=float) if observation.center else np.zeros((0,2))
        seen=(observation.state in {'measured','inferred'} and math.isfinite(observation.confidence) and
              cfg.confidence_min<=observation.confidence<=1 and len(path)>=3 and path.ndim==2 and
              np.isfinite(path).all() and np.all((path>=0)&(path<=1)))
        if seen:
            below=(path[:,1]-horizon)*9/16
            below,path=below[below>.012],path[below>.012]
            order=np.argsort(-below);below,path=below[order],path[order]
            floor=np.column_stack(((path[:,0]-.5)/below,FOCAL/below))*CAMERA_HEIGHT_CM
            floor[:,1]+=AXLE_BEHIND_CAMERA_CM
            seen=len(floor)>=3 and float(np.linalg.norm(np.diff(floor,axis=0),axis=1).sum())>4
        road=observation.evidence.get('remembered_road')
        if road is not None and observation.state=='inferred': floor,seen=np.asarray(road,float),True
        if seen:
            self.path,self.good_ns=floor,now_ns;self.lost_cm=loss=0.
            self.failed=False;self.motion_measured=True
        else:
            if self.path is None: return self._stop(now_ns,'no-road-seen-yet')
            self.lost_cm+=max(travelled,1e-6);loss=self.loss_progress(now_ns)
            # Once used up, only a road that is really seen again can restart motion.
            if self.failed or loss>=1.:
                self.failed=True;return self._stop(now_ns,'track-lost')
        forward,yaw=self._pending(now_ns)
        ahead=moved(self.path,forward,yaw)
        curvature,target=self._pursue(ahead)
        steering=float(np.clip(self.steering.straight+curvature/self.steering.gain,-1,1))
        throttle=cfg.max_throttle
        bend=abs(curvature)
        allowed=math.sqrt(cfg.corner_accel_cms2/max(bend,1e-4))
        before=self.previous.throttle if self.previous else 0.
        if self.speed>allowed and before>0: throttle=min(throttle,max(.5*cfg.max_throttle,before*allowed/self.speed))
        if loss==0.: self.held=throttle
        else: throttle=min(throttle,self.held*(1-.5*loss))
        if self.previous:
            steering=float(np.clip(steering,self.previous.steering-cfg.steering_rate*dt,self.previous.steering+cfg.steering_rate*dt))
        rate=cfg.recovery_rate if self.speed>.5 else cfg.start_rate
        throttle=min(throttle,before+rate*dt)
        command=DriveCommand(steering,throttle,now_ns,now_ns+int(cfg.command_ttl_s*1e9),observation.frame_id)
        self.previous=command;self.sent.append((now_ns,steering,throttle))
        capability=self.steering.gain
        return ControlPlan(command,self._image(target,horizon),float(min(1.,bend/capability)),
                           'floor-pursuit' if loss==0. else 'floor-pursuit-short-loss','',
                           None,self.speed/100,self.speed*cfg.delay_s/100,self._trajectory(steering,horizon))

    @staticmethod
    def _extended(path,reach):
        """Continue a road that ends before the lookahead with its own last bend."""
        missing=min(8.,reach-float(np.linalg.norm(path[-1])))
        if missing<=0 or len(path)<3: return path
        step=np.diff(path,axis=0);length=np.linalg.norm(step,axis=1)
        step,length=step[length>.2],length[length>.2]
        if len(step)<2: return path
        heading=np.unwrap(np.arctan2(step[:,0],step[:,1]));middle=np.cumsum(length)-length/2
        recent=middle>middle[-1]-9
        bend=float(np.polyfit(middle[recent],heading[recent],1)[0]) if np.ptp(middle[recent])>2 else 0.
        bend=float(np.clip(bend,-.09,.09));angle=heading[-1]+bend*length[-1]/2;points=[path[-1]]
        for _ in range(4):
            angle+=bend*missing/4;points.append(points[-1]+missing/4*np.array([math.sin(angle),math.cos(angle)]))
        return np.vstack((path,points[1:]))

    def _pursue(self,path):
        """Arc from the rear axle to the road point one lookahead away."""
        reach=self.config.lookahead_cm+self.config.lookahead_s*self.speed
        path=self._extended(path,reach)
        distance=np.linalg.norm(path,axis=1)
        beyond=np.flatnonzero((distance>=reach)&(path[:,1]>0))
        if len(beyond)==0: target=path[-1]
        elif beyond[0]==0:
            # The road starts farther than the lookahead: aim at its first point.
            target=path[0]
        else:
            a,b=path[beyond[0]-1],path[beyond[0]];low,high=distance[beyond[0]-1],distance[beyond[0]]
            target=a+(b-a)*(reach-low)/max(1e-6,high-low)
        return 2*float(target[0])/max(1.,float(target@target)),target

    @staticmethod
    def _image(point,horizon):
        depth=point[1]-AXLE_BEHIND_CAMERA_CM
        if depth<=1: return None
        below=FOCAL*CAMERA_HEIGHT_CM/depth
        x,y=.5+point[0]*below/CAMERA_HEIGHT_CM,horizon+below*16/9
        return (float(np.clip(x,0,1)),float(np.clip(y,0,1)))

    def _trajectory(self,steering,horizon):
        curvature=self.steering.curvature(steering);points=[]
        for arc in np.linspace(12.,28.,10):
            angle=curvature*arc
            x,z=((1-math.cos(angle))/curvature,math.sin(angle)/curvature) if abs(curvature)>1e-5 else (0.,arc)
            image=self._image(np.array([x,z]),horizon)
            if image and 0<image[0]<1 and 0<image[1]<1: points.append(image)
        return tuple(points)
