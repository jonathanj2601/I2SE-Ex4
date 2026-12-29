"""Lane following on the ground plane for the uncalibrated car.

The detected dashes are placed on the floor (cm from the rear axle), so a sideways
offset or a diagonal straight is a straight line, not a curve. The car's position is
predicted to the moment a new command takes effect, using its measured motion. From
there it compares lines the car can really drive and picks the best one in the lane.
"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np

from ..models import DriveCommand
from ..perception.ground import DEFAULT_HORIZON,FOCAL,_distances
from ..perception.motion import AXLE_BEHIND_CAMERA_CM,CAMERA_HEIGHT_CM,moved
from .predictive import ControlPlan

HALF_LANE_CM=5.6
# Car outline from the rear axle; from photos of the car, not measured.
BODY_MIDDLE_CM,NOSE_CM,HALF_WIDTH_CM=2.5,6.5,1.75

# 1/cm. The gentlest curve of Track 1 is about 1/36; the hand-drawn dashes of its straights
# look bent by less than STRAIGHT_BEND over 16 cm. Steering corrections there stay below TURNING.
STRAIGHT_BEND,TURNING=.013,.03


@dataclass(frozen=True)
class FloorConfig:
    max_throttle: float = 1.
    confidence_min: float = .58
    command_ttl_s: float = .15
    # Recordings 2338-2344 and 20261229: command sent -> motion visible in a received
    # frame is 0.20-0.30 s, plus about 0.05 s for processing and the 20 Hz sender, and
    # the wheels need a moment to turn.
    delay_s: float = .36
    # Curvature (1/cm) per steering byte and the byte that drives straight, relative
    # to the center byte; recordings 20261229. Starting values only: both are refined
    # from measured motion within limits.
    curvature_per_byte: float = .00084
    straight_bytes: float = -9.
    # Bytes between the center and each end of the verified profile.
    left_bytes: float = 32.
    right_bytes: float = 32.
    # Choice of the line, see `_choose`.
    horizon_cm: float = 22.
    horizon_s: float = .3
    first_share: float = .4         # Part of the horizon driven with the first curvature.
    edge_reserve_cm: float = .8     # Extra room between the car and the lane lines.
    edge_weight: float = 6.
    effort: float = .01
    softness: float = .02           # Lines this close to the best one are averaged.
    steering_rate: float = 6.
    start_rate: float = 2.          # Throttle per second when starting from rest.
    recovery_rate: float = 6.       # Back to the throttle held before a short loss.
    # Speed, see `SpeedHold`: on a straight, and as soon as a real curve is in view.
    # `steering_range` sets the curve speed from the throttle step of the profile. A
    # clear straight gets the whole active limit up to its braking point.
    cruise_cms: float = 60.
    curve_cms: float = 12.5
    brake_cms2: float = 15.         # Slowing that is planned for; the recorded car slows faster.
    brake_reserve_cm: float = 3.
    throttle_dead: float = 4.       # Throttle bytes above neutral at the smallest request ...
    throttle_span: float = 12.      # ... and from there to the active limit.
    throttle_rise: float = 40.      # Bytes per second.
    stall_s: float = 2.5            # At the limit without any motion.
    # Short loss: see `loss_progress`.
    loss_time_s: float = .80
    loss_distance_cm: float = 14.   # Floor motion measured during the loss.
    blind_distance_cm: float = 8.   # Floor motion not measured.

    def __post_init__(self):
        if any(not math.isfinite(v) for v in vars(self).values()): raise ValueError('Controller parameters must be finite')
        if not 0<self.max_throttle<=1 or not 0<=self.confidence_min<=1: raise ValueError('Invalid throttle or confidence limit')
        if not 0<self.loss_time_s<=1 or not 0<self.blind_distance_cm<=self.loss_distance_cm<=15: raise ValueError('A tolerated loss must stay short')
        if not abs(self.straight_bytes)<=20 or min(self.left_bytes,self.right_bytes)<16 or min(
                self.command_ttl_s,self.curvature_per_byte,self.horizon_cm,self.softness,self.steering_rate,
                self.start_rate,self.recovery_rate,self.cruise_cms,self.curve_cms,self.brake_cms2,
                self.throttle_span,self.throttle_rise,self.stall_s)<=0 or self.throttle_dead<0 or not 0<=self.delay_s<=.6:
            raise ValueError('Invalid controller parameters')


class SteeringModel:
    """Learns curvature = gain*(bytes-straight) from measured motion, bounded.

    Bytes count from the center of the profile, positive to the right, so the two
    sides may have different ranges. Internally in units of 32 bytes.
    """
    UNIT=32.

    def __init__(self,config):
        self.config=config;gain=config.curvature_per_byte*self.UNIT
        self.start=np.array([gain,-gain*config.straight_bytes/self.UNIT])
        self.reset()

    @staticmethod
    def _prior(): return np.diag((1/.006**2,1/.006**2))

    def reset(self):
        self.information=self._prior();self.vector=self.information@self.start

    def bytes(self,request):
        """Steering bytes from the center for a request between -1 and 1."""
        return request*(self.config.right_bytes if request>0 else self.config.left_bytes)

    def observe(self,request,forward_cm,yaw_rad):
        row=np.array([self.bytes(request)/self.UNIT,1.])*forward_cm;noise=.004+.10*abs(yaw_rad)
        keep=math.exp(-forward_cm/80.);prior=self._prior()
        self.information=keep*self.information+(1-keep)*prior+np.outer(row,row)/noise**2
        self.vector=keep*self.vector+(1-keep)*prior@self.start+row*yaw_rad/noise**2

    @property
    def gain(self):
        """Curvature per byte."""
        return float(np.clip(np.linalg.solve(self.information,self.vector)[0]/self.UNIT,.0005,.0016))

    @property
    def straight(self):
        return float(np.clip(-np.linalg.solve(self.information,self.vector)[1]/self.gain,-20,20))

    def curvature(self,request): return self.gain*(self.bytes(request)-self.straight)

    def request(self,curvature):
        """The request for a curvature, at most the end of the verified range."""
        offset=self.straight+curvature/self.gain
        return float(np.clip(offset/(self.config.right_bytes if offset>0 else self.config.left_bytes),-1,1))


class SpeedHold:
    """Holds a target speed with the speed measured from the floor picture.

    Recordings 20261229 at byte 144 give the starting point: about 1.35 cm/s per
    byte above 134 on a straight. Run 180320, with the wider steering, lost only about
    1 cm/s in the tightest turns. How that continues above 144 is unknown, so the small
    loss is assumed and the measured error adds the rest, separately for straights and
    for turns. The correction learned in one turn is then ready for the next and does
    not push the car on the straight between them.
    """
    PER_BYTE,MOVING=1.35,6.          # cm/s per byte; first moving byte above neutral.
    BEND,LOST=(0.,.015,.03,.05),(0.,.4,.6,1.)
    TIGHT=(0.,.018,.026,.035),(0.,.1,.9,1.)  # How much of the turn correction a bend uses.
    LAG_S=.6                         # Speed follows the throttle this slowly.
    PROPORTIONAL,INTEGRAL=.7,1.1     # Bytes per cm/s, and per cm/s and second.
    LARGEST=70.                      # Bytes of learned correction.
    MODEST=16.                       # Byte 144: the only throttle allowed without a measured speed.

    def __init__(self,config): self.config=config;self.reset()

    def reset(self):
        self.straight=self.turn=self.expected=self.offset=0.;self.blind_s=self.stalled_s=0.
        self.targets=deque(maxlen=60);self.smooth=self.filtered=0.;self.started=False

    def target(self,clear_cm):
        """Speed from which the car still slows to the curve speed within a clear distance."""
        cfg=self.config;room=max(0.,clear_cm-cfg.brake_reserve_cm)
        return min(cfg.cruise_cms,math.sqrt(cfg.curve_cms**2+2*cfg.brake_cms2*room))

    def update(self,goal,bend,bend_now,speed,measured,dt,now_ns):
        """Throttle request (0-1 of the active limit) for a goal in cm/s and a bend about to be driven."""
        if measured and goal>self.config.curve_cms+1 and goal>speed+1.5: return self._full(speed,dt,now_ns)
        cfg=self.config;full=goal;highest=cfg.max_throttle*cfg.throttle_span+cfg.throttle_dead
        if not self.started: self.started,self.smooth=True,(self.MODEST-self.MOVING)*self.PER_BYTE;self.expected=self.filtered=speed
        # The throttle rises gradually, so the speed the car should have does too.
        self.smooth=min(goal,self.smooth+self.PER_BYTE*cfg.throttle_rise*.7*dt);goal=self.smooth
        due=[t for stamp,t in self.targets if stamp<=now_ns-int(cfg.delay_s*1e9)]
        self.targets.append((now_ns,goal))
        reach=max(0.,(highest-self.MOVING)*self.PER_BYTE)
        if due: self.expected+=(min(due[-1],reach)-self.expected)*min(1.,dt/self.LAG_S)
        self.filtered+=(self.expected-self.filtered)*min(1.,dt/.12)  # As the measured speed is.
        error=self.filtered-speed;tight=np.interp(bend_now,*self.TIGHT)
        self.blind_s=0. if measured else self.blind_s+dt
        if measured:
            # At the limit a further rise is only stored up and would overshoot later. While
            # braking, being too fast says nothing about the throttle that a turn needs.
            if full<=cfg.curve_cms+1 and (error<0 or self.offset<highest-.5):
                change=self.INTEGRAL*error*dt
                self.straight=float(np.clip(self.straight+(1-tight)*change,-self.LARGEST,self.LARGEST))
                self.turn=float(np.clip(self.turn+tight*change,-self.LARGEST,self.LARGEST))
            self.stalled_s=self.stalled_s+dt if speed<1. and self.offset>=highest-.5 else 0.
        ahead=float(np.interp(bend,self.BEND,self.LOST));share=float(np.interp(bend,*self.TIGHT))
        wanted=self.MOVING+(goal+ahead)/self.PER_BYTE+(1-share)*self.straight+share*self.turn
        if measured: wanted+=self.PROPORTIONAL*float(np.clip(error,-15,10))
        # A guess is never a reason for more throttle.
        if not measured: wanted=min(wanted,max(self.offset,min(highest,self.MODEST)))
        if self.blind_s>.4: wanted=min(wanted,self.MODEST)
        if measured and speed>max(1.35*full,full+6): wanted=0.  # Too fast: coast.
        self.offset=float(np.clip(min(wanted,max(self.offset,cfg.throttle_dead)+cfg.throttle_rise*dt),0,highest))
        return float(np.clip((self.offset-cfg.throttle_dead)/cfg.throttle_span,0,cfg.max_throttle))


    def _full(self,speed,dt,now_ns):
        """The whole active limit on a clear straight, reached at the usual rate.

        Nothing is learned here: at the limit the speed is not held, only reached.
        Braking then starts from the speed the car really has.
        """
        cfg=self.config;highest=cfg.max_throttle*cfg.throttle_span+cfg.throttle_dead
        self.started=True;self.blind_s=0.;self.smooth=self.expected=self.filtered=speed
        self.targets.append((now_ns,speed))
        self.stalled_s=self.stalled_s+dt if speed<1. and self.offset>=highest-.5 else 0.
        self.offset=min(highest,max(self.offset,cfg.throttle_dead)+cfg.throttle_rise*dt)
        return float(np.clip((self.offset-cfg.throttle_dead)/cfg.throttle_span,0,cfg.max_throttle))


STRAIGHT_BYTE=119  # This car, recordings 20261229; a measured profile overrides it.


def steering_range(calibration,straight_byte=STRAIGHT_BYTE,curvature_per_byte=FloorConfig.curvature_per_byte):
    """FloorConfig values for a byte calibration; positive bytes turn right."""
    forward=abs(calibration.throttle_forward-calibration.throttle_neutral);span=forward-calibration.throttle_deadband
    # Run 20261229_180320 took its turns at 11 cm/s at byte 144, a quarter of the time above
    # 12.5. Each 8 bytes add 2.1, so a step back really is slower; 23 is the simulated limit.
    curve=float(np.clip(12.5+(forward-16)*2.1/8,12.5,23))
    center=calibration.steering_center;side=1 if calibration.steering_right>center else -1
    return {'curve_cms':curve,
            'left_bytes':abs(calibration.steering_left-center)*calibration.steering_limit,
            'right_bytes':abs(calibration.steering_right-center)*calibration.steering_limit,
            'throttle_dead':float(calibration.throttle_deadband),'throttle_span':float(span*calibration.throttle_limit),
            'straight_bytes':float((straight_byte-center)*side),'curvature_per_byte':curvature_per_byte}


class FloorController:
    homography=None  # Same interface as PredictiveController in the camera loop.

    def __init__(self,config=None):
        self.config=config or FloorConfig();self.steering=SteeringModel(self.config);self.hold=SpeedHold(self.config);self.reset()

    def reset(self):
        self.steering.reset();self.hold.reset()
        self.path=None;self.speed=0.;self.sent=deque(maxlen=40)
        self.odometer=0.;self.curve_at=deque(maxlen=5)
        self.previous=None;self.good_ns=None;self.lost_cm=0.;self.held=0.;self.failed=False;self.motion_measured=False;self.stalled=False

    @property
    def loss_limit_s(self): return self.config.loss_time_s

    def forget_commands(self):
        """Commands planned so far were not transmitted (countdown or preview)."""
        self.previous=None;self.sent.clear();self.failed=False;self.hold.reset()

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
        self.previous=neutral;self.sent.append((now_ns,0.,0.));self.hold.reset()
        return ControlPlan(neutral,None,0.,'stopped',reason,model_speed_mps=self.speed/100)

    def plan(self,observation,now_ns):
        """Next command. A stall, like a used-up loss, stays neutral; it ends the run."""
        cfg=self.config
        if not isinstance(now_ns,int) or now_ns<0: raise ValueError('A nonnegative monotonic integer timestamp is required')
        dt=max(0.,min(.2,(now_ns-self.previous.created_ns)/1e9)) if self.previous else .04
        motion=observation.evidence.get('motion')
        travelled=self._measure(motion,now_ns)
        if self.stalled: return self._stop(now_ns,'stalled')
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
        curvature,target=self._choose(ahead,observation.evidence.get('half_lane_cm') or HALF_LANE_CM)
        steering=self.steering.request(curvature)
        bend=abs(curvature)
        before=self.previous.throttle if self.previous else 0.
        request=self._request_at(now_ns-int(cfg.delay_s*1e9))
        now_bend=abs(self.steering.curvature(request)) if request is not None else 0.
        # The path already starts where the car will be when this command takes effect.
        # Road that is not in view may be a curve, so it does not count as clear.
        # One badly placed dash must not brake the car, hence the median of five pictures.
        self.odometer+=travelled;self.curve_at.append(self.odometer+self._clear(ahead))
        clear=float(np.median(self.curve_at))-self.odometer
        goal=self.hold.target(clear if max(bend,now_bend)<TURNING else 0.)
        throttle=self.hold.update(goal,bend,now_bend,self.speed,bool(motion and motion['reliable']),dt,now_ns)
        if self.hold.stalled_s>cfg.stall_s:
            self.stalled=True;return self._stop(now_ns,'stalled')
        if loss==0.: self.held=throttle
        else: throttle=min(throttle,self.held*(1-.5*loss))
        if self.previous:
            steering=float(np.clip(steering,self.previous.steering-cfg.steering_rate*dt,self.previous.steering+cfg.steering_rate*dt))
        rate=cfg.recovery_rate if self.speed>.5 else cfg.start_rate
        throttle=min(throttle,before+rate*dt)
        command=DriveCommand(steering,throttle,now_ns,now_ns+int(cfg.command_ttl_s*1e9),observation.frame_id)
        self.previous=command;self.sent.append((now_ns,steering,throttle))
        capability=max(1e-4,abs(self.steering.curvature(math.copysign(1.,curvature))))
        return ControlPlan(command,self._image(target,horizon),float(min(1.,bend/capability)),
                           'floor-line' if loss==0. else 'floor-line-short-loss','',
                           goal/100,self.speed/100,self.speed*cfg.delay_s/100,self._trajectory(steering,horizon))

    @staticmethod
    def _extended(path,reach):
        """Continue a road that ends before the horizon with its own last bend."""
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

    def _choose(self,path,half_lane):
        """Curvature of the best line inside the lane, within the real steering range.

        Every line holds one curvature, then a second one. Staying on the dashes is
        best where the car can turn tightly enough. Where it cannot, lines that wait
        end up wide, so an earlier turn along the inside of the curve wins.
        """
        cfg=self.config;path=self._extended(path,cfg.horizon_cm)
        along=np.r_[0,np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))]
        if len(path)>12:  # Enough detail, and half the time.
            grid=np.linspace(0,along[-1],12);path=np.column_stack([np.interp(grid,along,path[:,k]) for k in (0,1)])
        low,high=self.steering.curvature(-1.),self.steering.curvature(1.)
        options=np.linspace(low,high,13);first,second=(v.ravel() for v in np.meshgrid(options,options,indexing='ij'))
        steps=12;reach=min(cfg.horizon_cm+cfg.horizon_s*self.speed,float(path[-1]@path[-1])**.5+2.);ds=reach/steps
        # Rear axle positions; the wheels need a little time to turn.
        bend=np.where(np.arange(steps)[None]<steps*cfg.first_share,first[:,None],second[:,None])
        heading=np.cumsum(bend*ds,axis=1);middle=heading-bend*ds/2
        x,z=np.cumsum(np.sin(middle),axis=1)*ds,np.cumsum(np.cos(middle),axis=1)*ds
        # Judge the middle of the body and the nose, not only the axle.
        cost=np.zeros(len(first));free=max(1.,half_lane-HALF_WIDTH_CM-cfg.edge_reserve_cm)
        for ahead,weight in ((BODY_MIDDLE_CM,1.),(NOSE_CM,.3)):
            points=np.stack((x+ahead*np.sin(heading),z+ahead*np.cos(heading)),axis=-1).reshape(-1,2)
            away=_distances(points,path)[0].reshape(len(first),steps)
            away=np.where(points[:,1].reshape(len(first),steps)<path[0][1],0.,away)
            cost+=weight*((away/half_lane)**2+cfg.edge_weight*np.maximum(0,away-free)**2/half_lane**2).mean(axis=1)
        cost+=cfg.effort*((second-first)/(high-low))**2
        best=int(np.argmin(cost));near=cost<=cost[best]+cfg.softness
        weight=np.exp(-(cost[near]-cost[best])/(cfg.softness/3))
        curvature=float((first[near]*weight).sum()/weight.sum())
        return curvature,np.array([x[best,-1],z[best,-1]])

    @staticmethod
    def _clear(path,window=16.):
        """Straight road in view (cm) ahead of the nose, up to the first curve or the last dash."""
        along=np.r_[0,np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))];first=max(0.,float(path[0][1])-NOSE_CM)
        if along[-1]<window: return 0.
        starts=np.linspace(0,along[-1]-window,max(2,int((along[-1]-window)/2)+1))
        a,b,c=(np.column_stack([np.interp(starts+d,along,path[:,k]) for k in (0,1)]) for d in (0,window/2,window))
        curved=np.flatnonzero(np.linalg.norm(b-(a+c)/2,axis=1)*8/window**2>STRAIGHT_BEND)
        return first+float(starts[curved[0]] if len(curved) else along[-1])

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
