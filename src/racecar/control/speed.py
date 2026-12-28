"""Curvature and visibility-constrained speed profiles in calibrated metric space."""
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class SpeedEnvelope:
    target_mps: float
    curvature_max: float
    visible_distance_m: float
    visibility_limit_mps: float
    curvature_limit_mps: float
    profile_mps: tuple
    arc_length_m: tuple


def stopping_speed(distance_m,braking_mps2,latency_s):
    """Solve v*latency + v²/(2*braking) <= available distance."""
    if not all(math.isfinite(v) for v in (distance_m,braking_mps2,latency_s)):
        raise ValueError('Finite stopping model parameters required')
    if braking_mps2<=0 or latency_s<0: raise ValueError('Invalid stopping model')
    distance=max(0,distance_m)
    return math.sqrt((braking_mps2*latency_s)**2+2*braking_mps2*distance)-braking_mps2*latency_s


def speed_envelope(path,*,max_speed_mps=.8,lateral_accel_mps2=.8,braking_mps2=1.2,
                   latency_s=.15,margin_m=.03,confidence=1.):
    """No route/map/state truth: path must come from the current camera evidence.

    Point coordinates are forward/right metres, in near-to-far driving order.
    Backward propagation ensures future curvature can be reached under braking.
    Visibility additionally reserves enough space to stop if evidence ends.
    """
    points=np.asarray(path,float)
    values=(max_speed_mps,lateral_accel_mps2,braking_mps2,latency_s,margin_m,confidence)
    if (points.ndim!=2 or points.shape[1]!=2 or len(points)<3 or not np.isfinite(points).all()
            or not all(math.isfinite(v) for v in values)):
        raise ValueError('Finite metric path and speed parameters required')
    if min(max_speed_mps,lateral_accel_mps2,braking_mps2)<=0 or min(latency_s,margin_m)<0 or not 0<=confidence<=1:
        raise ValueError('Invalid speed envelope limits')
    points=np.vstack(([0.,0.],points))
    spacing=np.linalg.norm(np.diff(points,axis=0),axis=1)
    if np.min(spacing)<1e-5: raise ValueError('Metric path contains duplicate points')
    arc=np.r_[0,np.cumsum(spacing)]
    curvature=np.zeros(len(points))
    for i in range(1,len(points)-1):
        a=points[i]-points[i-1];b=points[i+1]-points[i];c=points[i+1]-points[i-1]
        curvature[i]=abs(2*(a[0]*b[1]-a[1]*b[0]))/max(1e-9,np.linalg.norm(a)*np.linalg.norm(b)*np.linalg.norm(c))
    curvature[0]=curvature[1];curvature[-1]=curvature[-2]
    # A single handmade dash can be imperfect; never average away the strongest
    # upcoming turn, but limit speed using the complete observed path.
    caps=np.minimum(max_speed_mps,np.sqrt(lateral_accel_mps2/np.maximum(curvature,1e-6)))
    confidence_scale=.35+.65*confidence**2
    caps*=confidence_scale
    available=max(0,float(arc[-1])-margin_m)
    visibility=stopping_speed(available,braking_mps2,latency_s)
    for i in range(len(caps)-2,-1,-1):
        # Reserve reaction travel as well as braking travel before each curve.
        distance=max(0,float(spacing[i])-max_speed_mps*latency_s/(len(caps)-1))
        caps[i]=min(caps[i],math.sqrt(caps[i+1]**2+2*braking_mps2*distance))
    target=min(float(caps[0]),visibility)
    return SpeedEnvelope(target,float(max(curvature)),float(arc[-1]),visibility,
                         float(min(caps)),tuple(float(v) for v in caps),tuple(float(v) for v in arc))
