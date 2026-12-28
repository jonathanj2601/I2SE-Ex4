"""A useful image-space baseline and calibrated pure-pursuit alternative."""
from dataclasses import dataclass
import math

import numpy as np

from ..models import DriveCommand
from ..perception.vision import RoadObservation
from .speed import speed_envelope


@dataclass(frozen=True)
class ControllerConfig:
    max_throttle: float = .30
    min_throttle: float = .07
    steering_gain: float = 1.8
    steering_rate: float = 3.0
    acceleration_rate: float = .4
    confidence_min: float = .58
    command_ttl_s: float = .15
    wheelbase_m: float = .08
    max_steering_rad: float = .45
    speed_strategy: str = 'predictive'
    max_speed_mps: float = .8
    acceleration_mps2: float = 1.
    braking_mps2: float = 1.2
    lateral_accel_mps2: float = .8
    transport_latency_s: float = .10
    response_tau_s: float = .25

    def __post_init__(self):
        values = vars(self)
        if any(not math.isfinite(v) for k,v in values.items() if k!='speed_strategy'):
            raise ValueError("Controller parameters must be finite")
        if not 0 <= self.min_throttle <= self.max_throttle <= 1:
            raise ValueError("Invalid throttle limits")
        if min(self.steering_rate,self.acceleration_rate,self.command_ttl_s,
               self.wheelbase_m,self.max_steering_rad,self.steering_gain)<=0:
            raise ValueError("Rates and physical dimensions must be positive")
        if not 0<=self.confidence_min<=1 or self.max_steering_rad>=math.pi/2:
            raise ValueError('Invalid confidence threshold or steering angle')
        if self.speed_strategy not in {'baseline','predictive'}:
            raise ValueError('Unknown speed strategy')
        if min(self.max_speed_mps,self.acceleration_mps2,self.braking_mps2,
               self.lateral_accel_mps2,self.response_tau_s)<=0 or self.transport_latency_s<0:
            raise ValueError('Invalid dynamics calibration')


@dataclass(frozen=True)
class ControlPlan:
    command: DriveCommand
    target: tuple[float,float] | None
    curvature_proxy: float
    method: str
    reason: str = ""
    target_speed_mps: float | None = None
    model_speed_mps: float | None = None
    stopping_distance_m: float | None = None
    trajectory: tuple = ()


class PredictiveController:
    def __init__(self, config=None, image_to_ground=None):
        self.config = config or ControllerConfig()
        self.homography = None
        if image_to_ground is not None:
            matrix = np.asarray(image_to_ground,dtype=float)
            if (matrix.shape != (3,3) or not np.isfinite(matrix).all() or
                    not math.isfinite(float(np.linalg.cond(matrix))) or np.linalg.cond(matrix)>1e8):
                raise ValueError("Calibration must be an invertible 3x3 matrix")
            self.homography = matrix
        self.previous = None
        self.model_speed=0.

    def reset(self):
        self.previous = None
        self.model_speed=0.

    def plan(self, observation: RoadObservation, now_ns: int) -> ControlPlan:
        cfg = self.config
        ttl = int(cfg.command_ttl_s*1e9)
        if not isinstance(now_ns,int) or now_ns<0:
            raise ValueError('A nonnegative monotonic integer timestamp is required')
        dt=max(0,min(.2,(now_ns-self.previous.created_ns)/1e9)) if self.previous else .05
        if self.previous:
            requested=self.previous.throttle*cfg.max_speed_mps
            change=(requested-self.model_speed)*min(1,dt/cfg.response_tau_s)
            self.model_speed+=float(np.clip(change,-cfg.braking_mps2*dt,cfg.acceleration_mps2*dt))
        if (observation.state not in {"measured","inferred"} or
                not math.isfinite(observation.confidence) or not 0<=observation.confidence<=1 or
                observation.confidence<cfg.confidence_min or len(observation.center)<3):
            neutral = DriveCommand.neutral(now_ns,ttl)
            self.previous = neutral
            return ControlPlan(neutral,None,0,"stopped","unreliable-observation")
        path = np.asarray(observation.center,dtype=float)
        if (path.ndim!=2 or path.shape[1]!=2 or not np.isfinite(path).all() or
                np.any((path<0)|(path>1)) or np.ptp(path[:,1])<.10):
            self.previous = DriveCommand.neutral(now_ns,ttl)
            return ControlPlan(self.previous,None,0,"stopped","invalid-path")
        ordered = path[np.argsort(path[:,1])]
        y,x = ordered[:,1],ordered[:,0]
        near,mid,far = [float(np.interp(v,y,x)) for v in [.90,.75,.60]]
        bend = float(np.clip(abs(far-2*mid+near)*8 + abs(far-near)*2,0,1))
        previous_throttle = self.previous.throttle if self.previous else 0
        target_y = float(np.clip(.64+.16*bend-.08*previous_throttle,max(.52,float(y[0])),min(.88,float(y[-1]))))
        target_x = float(np.interp(target_y,y,x))
        steering = cfg.steering_gain*2*(target_x-.5) + .8*(mid-near)
        method = "image-space"
        desired_speed=None;stopping_distance=None;trajectory=()
        if self.homography is not None:
            if cfg.speed_strategy=='predictive':
                homogeneous=np.c_[ordered[::-1],np.ones(len(ordered))]@self.homography.T
                good=np.abs(homogeneous[:,2])>1e-8
                metric=homogeneous[good,:2]/homogeneous[good,2,None]
                metric=metric[np.isfinite(metric).all(axis=1)&(metric[:,0]>.025)&(metric[:,0]<1.5)]
                if len(metric)>=4:
                    fit=np.polyfit(metric[:,0],metric[:,1],2,w=1/(.05+metric[:,0]))
                    forward=np.linspace(metric[0,0],metric[-1,0],10)
                    metric=np.column_stack((forward,np.polyval(fit,forward)))
                if len(metric)<3:
                    self.previous=DriveCommand.neutral(now_ns,ttl)
                    return ControlPlan(self.previous,None,0,'stopped','insufficient-metric-evidence')
                latency=cfg.transport_latency_s+max(0,observation.processing_ms)/1000
                envelope=speed_envelope(metric,max_speed_mps=max(.001,cfg.max_speed_mps*cfg.max_throttle),
                    lateral_accel_mps2=cfg.lateral_accel_mps2,braking_mps2=cfg.braking_mps2,
                    latency_s=latency,confidence=observation.confidence)
                desired_speed=envelope.target_mps
                lookahead=min(.35,.08+.45*self.model_speed+latency*self.model_speed)
                lookahead=max(.08,lookahead/(1+min(1,envelope.curvature_max*cfg.wheelbase_m)))
                distances=np.r_[0,np.cumsum(np.linalg.norm(np.diff(np.vstack(([0.,0.],metric)),axis=0),axis=1))]
                path_with_origin=np.vstack(([0.,0.],metric))
                target_ground=np.array([np.interp(lookahead,distances,path_with_origin[:,i]) for i in (0,1)])
                projected=np.linalg.solve(self.homography,np.r_[target_ground,1.])
                if abs(projected[2])>1e-8:
                    target_x,target_y=projected[:2]/projected[2]
                stopping_distance=self.model_speed*latency+self.model_speed**2/(2*cfg.braking_mps2)
            ground = self.homography@np.array([target_x,target_y,1.])
            if abs(ground[2])<1e-9:
                return ControlPlan(DriveCommand.neutral(now_ns,ttl),None,0,"stopped","invalid-calibration-projection")
            forward,right = ground[:2]/ground[2]
            if forward<=0:
                return ControlPlan(DriveCommand.neutral(now_ns,ttl),None,0,"stopped","target-behind-camera")
            curvature = 2*right/(forward*forward+right*right)
            steering = math.atan(cfg.wheelbase_m*curvature)/cfg.max_steering_rad
            # Image-space bending includes perspective. Once metric calibration
            # exists, scale speed by the inferred curvature relative to capability.
            feasible_curvature=math.tan(cfg.max_steering_rad)/cfg.wheelbase_m
            bend=float(np.clip(abs(curvature)/feasible_curvature,0,1))
            method = "calibrated-pure-pursuit"
            if desired_speed is not None: method='predictive-speed-pure-pursuit'
        steering = float(np.clip(steering,-1,1))
        if abs(steering)<.025:
            steering=0.
        throttle = cfg.max_throttle*(1-.75*bend)*min(1,observation.confidence)
        throttle = max(cfg.min_throttle,throttle)
        if desired_speed is not None:
            acceleration=float(np.clip((desired_speed-self.model_speed)/.20,
                                       -cfg.braking_mps2,cfg.acceleration_mps2))
            throttle=float(np.clip((self.model_speed+cfg.response_tau_s*acceleration)/cfg.max_speed_mps,
                                   0,cfg.max_throttle))
            if stopping_distance>envelope.visible_distance_m-.03 and self.model_speed>desired_speed:
                throttle=0.
        if observation.state=="inferred":
            # Metric mode already limits uncertainty, curvature and stopping
            # distance. The uncalibrated image baseline keeps its cautious cap.
            throttle=min(throttle,.12 if desired_speed is None else cfg.max_throttle*.65)
        if self.previous:
            steering = float(np.clip(steering,self.previous.steering-cfg.steering_rate*dt,
                                    self.previous.steering+cfg.steering_rate*dt))
            throttle = min(throttle,self.previous.throttle+cfg.acceleration_rate*dt)
        command = DriveCommand(steering,throttle,now_ns,now_ns+ttl,observation.frame_id)
        self.previous = command
        if self.homography is not None:
            arc=np.linspace(.025,min(.5,.12+.6*max(self.model_speed,desired_speed or 0)),12)
            k=math.tan(steering*cfg.max_steering_rad)/cfg.wheelbase_m
            forward=arc if abs(k)<1e-6 else np.sin(k*arc)/k
            right=np.zeros_like(arc) if abs(k)<1e-6 else (1-np.cos(k*arc))/k
            projected=np.linalg.solve(self.homography,np.vstack((forward,right,np.ones_like(arc))))
            pixels=(projected[:2]/projected[2]).T
            trajectory=tuple(tuple(float(v) for v in p) for p in pixels if np.isfinite(p).all() and np.all((p>=0)&(p<=1)))
        return ControlPlan(command,(float(target_x),float(target_y)),bend,method,'',
                           desired_speed,self.model_speed if self.homography is not None else None,
                           stopping_distance,trajectory)
