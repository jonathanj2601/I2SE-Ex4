"""A useful image-space baseline and calibrated pure-pursuit alternative."""
from dataclasses import dataclass
import math

import numpy as np

from ..models import DriveCommand
from ..perception.vision import RoadObservation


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

    def __post_init__(self):
        values = vars(self)
        if any(not math.isfinite(v) for v in values.values()):
            raise ValueError("Controller parameters must be finite")
        if not 0 <= self.min_throttle <= self.max_throttle <= 1:
            raise ValueError("Invalid throttle limits")
        if min(self.steering_rate,self.acceleration_rate,self.command_ttl_s,
               self.wheelbase_m,self.max_steering_rad)<=0:
            raise ValueError("Rates and physical dimensions must be positive")


@dataclass(frozen=True)
class ControlPlan:
    command: DriveCommand
    target: tuple[float,float] | None
    curvature_proxy: float
    method: str
    reason: str = ""


class PredictiveController:
    def __init__(self, config=None, image_to_ground=None):
        self.config = config or ControllerConfig()
        self.homography = None
        if image_to_ground is not None:
            matrix = np.asarray(image_to_ground,dtype=float)
            if matrix.shape != (3,3) or not np.isfinite(matrix).all() or abs(np.linalg.det(matrix))<1e-9:
                raise ValueError("Calibration must be an invertible 3x3 matrix")
            self.homography = matrix
        self.previous = None

    def reset(self):
        self.previous = None

    def plan(self, observation: RoadObservation, now_ns: int) -> ControlPlan:
        cfg = self.config
        ttl = int(cfg.command_ttl_s*1e9)
        if observation.state not in {"measured","inferred"} or observation.confidence<cfg.confidence_min or len(observation.center)<3:
            neutral = DriveCommand.neutral(now_ns,ttl)
            self.previous = neutral
            return ControlPlan(neutral,None,0,"stopped","unreliable-observation")
        path = np.asarray(observation.center,dtype=float)
        if path.ndim!=2 or path.shape[1]!=2 or not np.isfinite(path).all():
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
        if self.homography is not None:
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
        steering = float(np.clip(steering,-1,1))
        if abs(steering)<.025:
            steering=0.
        throttle = cfg.max_throttle*(1-.75*bend)*min(1,observation.confidence)
        throttle = max(cfg.min_throttle,throttle)
        if observation.state=="inferred":
            throttle=min(throttle,.12)
        if self.previous:
            dt = max(0,min(.2,(now_ns-self.previous.created_ns)/1e9))
            steering = float(np.clip(steering,self.previous.steering-cfg.steering_rate*dt,
                                    self.previous.steering+cfg.steering_rate*dt))
            throttle = min(throttle,self.previous.throttle+cfg.acceleration_rate*dt)
        command = DriveCommand(steering,throttle,now_ns,now_ns+ttl,observation.frame_id)
        self.previous = command
        return ControlPlan(command,(target_x,target_y),bend,method)
