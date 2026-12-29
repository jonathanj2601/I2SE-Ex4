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
    # Command planned -> turning visible in a received frame. Runs 20261229_180320 and
    # _185433: 0.18-0.20 s after the packet, which waits about 0.03 s for the sender.
    # Assuming .36 made the wheels swing from end to end above 30 cm/s.
    delay_s: float = .28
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
    speed_reserve_s: float = .15    # ... and more of it per cm/s above `calm_cms`.
    edge_weight: float = 6.
    effort: float = .01
    view_weight: float = 10.        # Pointing more than `view_lag` rad away from the road.
    view_lag: float = .1
    softness: float = .02           # Lines this close to the best one are averaged.
    steering_rate: float = 6.
    # On a straight the car aims at a point ahead, see `_aim`: the faster, the farther and
    # gentler, and above `calm_cms` with slower wheels. A turn in view gets the full
    # authority back. A hand-drawn line is no better than `soft_cm`.
    calm_cms: float = 14.
    aim_cm: float = 14.
    aim_s: float = .6
    soft_cm: float = .7
    outward: float = .03            # Curvature (1/cm) away from a turn in view, at `outward_cms`.
    outward_cms: float = 20.
    start_rate: float = 2.          # Throttle per second when starting from rest.
    recovery_rate: float = 6.       # Back to the throttle held before a short loss.
    # Speed, see `SpeedHold` and `SPEED_STEPS`: on a straight, and in a real curve.
    cruise_cms: float = 26.
    curve_cms: float = 18.
    brake_cms2: float = 10.         # Run 20261229_185433 slowed from 33 to 23 in a second.
    brake_reserve_cm: float = 3.
    throttle_dead: float = 4.       # Throttle bytes above neutral at the smallest request ...
    throttle_span: float = 12.      # ... and from there to the active limit.
    throttle_rise: float = 40.      # Bytes per second when starting from rest.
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
                self.command_ttl_s,self.curvature_per_byte,self.horizon_cm,self.aim_cm,self.softness,self.steering_rate,self.calm_cms,self.soft_cm,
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
        # Every run fits within 12% of the starting value. A much lower estimate only means
        # that commands and motion were compared at the wrong moments, and it would double
        # every correction: that is how the swinging of run 20261229_185433 grew.
        start=self.config.curvature_per_byte
        return float(np.clip(np.linalg.solve(self.information,self.vector)[0]/self.UNIT,.93*start,1.25*start))

    @property
    def straight(self):
        return float(np.clip(-np.linalg.solve(self.information,self.vector)[1]/self.gain,-20,20))

    def curvature(self,request): return self.gain*(self.bytes(request)-self.straight)

    def request(self,curvature):
        """The request for a curvature, at most the end of the verified range."""
        offset=self.straight+curvature/self.gain
        return float(np.clip(offset/(self.config.right_bytes if offset>0 else self.config.left_bytes),-1,1))


class SpeedHold:
    """Holds a target speed with a smooth throttle inside the active limit.

    The byte for a speed comes first; only the average speed corrects it, slowly and by
    a few bytes. The speed of the car pulses twice a second whatever the throttle does,
    and following that pulse stalled run 20261229_182946. Bytes count above neutral.
    """
    # Byte 144 gave 11-13 cm/s in runs 20261229_180320 and _185433. Byte 152 gave 22 cm/s in
    # _182946 but passed 33 in _185433, so the slope is a middle value and gets corrected.
    KNOWN_BYTE,KNOWN_CMS,PER_BYTE=16.,12.,2.4
    KEEP=14.                         # Byte 142 keeps the car rolling; only a lost road goes lower.
    MODEST=16.                       # Byte 144: the only throttle allowed without a measured speed.
    AVERAGE_S=.5                     # One pulse.
    PROPORTIONAL,AT_ONCE=.2,2.       # Bytes per cm/s, and at most.
    CORRECTION,CORRECTION_RATE,LARGEST=.35,4.,4.  # Bytes/s per cm/s, bytes/s, bytes.
    CHANGE=20.                       # Bytes per second, once the car is rolling.
    FASTER=15.                       # cm/s2; a goal that flickers must not shake the throttle.

    def __init__(self,config): self.config=config;self.reset()

    def reset(self):
        self.average=self.correction=self.offset=self.blind_s=self.stalled_s=0.;self.goal=self.config.curve_cms

    @property
    def highest(self): return self.config.max_throttle*self.config.throttle_span+self.config.throttle_dead

    def byte(self,speed): return min(self.highest,max(self.KEEP,self.KNOWN_BYTE+(speed-self.KNOWN_CMS)/self.PER_BYTE))

    def target(self,clear_cm):
        """Speed from which the car still slows to the curve speed within a clear distance."""
        cfg=self.config;room=max(0.,clear_cm-cfg.brake_reserve_cm)
        return min(cfg.cruise_cms,math.sqrt(cfg.curve_cms**2+2*cfg.brake_cms2*room))

    def update(self,goal,speed,measured,dt):
        """Throttle request (0-1 of the active limit); goal is the `target` of the road ahead."""
        cfg=self.config;highest=self.highest
        self.goal=goal=float(np.clip(goal,self.goal-2*self.FASTER*dt,self.goal+self.FASTER*dt))
        self.blind_s=0. if measured else self.blind_s+dt
        if measured:
            self.average+=(speed-self.average)*min(1.,dt/self.AVERAGE_S);error=goal-self.average
            step=float(np.clip(self.CORRECTION*error,-self.CORRECTION_RATE,self.CORRECTION_RATE))*dt
            # A car that hardly moves may slowly get the whole limit.
            most=highest if self.average<.35*cfg.curve_cms else max(self.LARGEST,self.correction-self.CORRECTION_RATE*dt)
            # At either end of the range more correction would only have to be undone later.
            if not (step>0 and self.offset>=highest or step<0 and self.offset<=self.KEEP):
                self.correction=float(np.clip(self.correction+step,-self.LARGEST,most))
        else: error=0.
        wanted=self.byte(goal)+self.correction+float(np.clip(self.PROPORTIONAL*error,-self.AT_ONCE,self.AT_ONCE))
        wanted=min(highest,max(self.KEEP,wanted))
        # A guess is never a reason for more throttle.
        if not measured: wanted=min(wanted,max(self.offset,self.MODEST))
        if self.blind_s>.4: wanted,self.offset=min(wanted,self.MODEST),min(self.offset,self.MODEST)
        rise=self.CHANGE if self.offset>=self.KEEP else cfg.throttle_rise
        offset=max(self.offset,cfg.throttle_dead)
        self.offset=float(np.clip(wanted,offset-self.CHANGE*dt,min(highest,offset+rise*dt)))
        if measured: self.stalled_s=self.stalled_s+dt if speed<1. and self.offset>=highest-.5 else 0.
        return float(np.clip((self.offset-cfg.throttle_dead)/cfg.throttle_span,0,cfg.max_throttle))


# Target speeds (cm/s) on straights and in turns. Each step needs a clean run at the one before.
SPEED_STEPS=((26,18),(28,20),(29,21),(30,22))


def target_speeds(profile):
    """FloorConfig values for the approved speed step of a profile; the first without one."""
    step=tuple(profile.get('target_speed_cms',SPEED_STEPS[0]))
    if step not in SPEED_STEPS: raise ValueError(f'Only these target speeds exist: {SPEED_STEPS}')
    return {'cruise_cms':float(step[0]),'curve_cms':float(step[1])}


STRAIGHT_BYTE=119  # This car, recordings 20261229; a measured profile overrides it.


def steering_range(calibration,straight_byte=STRAIGHT_BYTE,curvature_per_byte=FloorConfig.curvature_per_byte):
    """FloorConfig values for a byte calibration; positive bytes turn right."""
    forward=abs(calibration.throttle_forward-calibration.throttle_neutral);span=forward-calibration.throttle_deadband
    center=calibration.steering_center;side=1 if calibration.steering_right>center else -1
    return {'left_bytes':abs(calibration.steering_left-center)*calibration.steering_limit,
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
            # Learn only while the wheels were steady: the exact delay is not known.
            around=[self._request_at(now_ns-int((self.config.delay_s+d)*1e9)) for d in (-.08,0.,.08)]
            if None not in around and np.ptp([self.steering.bytes(q) for q in around])<8 and travelled>.03:
                self.steering.observe(around[1],travelled,yaw)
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
        self.odometer+=travelled;self.curve_at.append(self.odometer+(self._clear(ahead) if max(bend,now_bend)<TURNING else 0.))
        clear=float(np.median(self.curve_at))-self.odometer
        goal=self.hold.target(clear)
        throttle=self.hold.update(goal,self.speed,bool(motion and motion['reliable']),dt)
        if self.hold.stalled_s>cfg.stall_s:
            self.stalled=True;return self._stop(now_ns,'stalled')
        if loss==0.: self.held=throttle
        else: throttle=min(throttle,self.held*(1-.5*loss))
        if self.previous:
            # The same sideways motion per second needs slower wheels at a higher speed.
            calm=self._calm(ahead);step=cfg.steering_rate*dt*(1-calm+calm*min(1.,cfg.calm_cms/max(1e-6,self.speed)))
            steering=float(np.clip(steering,self.previous.steering-step,self.previous.steering+step))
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
        On a straight many lines are equally good and their choice jumps with the noise
        of the dashes, so there the car just aims ahead.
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
        cost=np.zeros(len(first));free=max(1.,half_lane-HALF_WIDTH_CM-cfg.edge_reserve_cm-cfg.speed_reserve_s*max(0.,self.speed-cfg.calm_cms))
        for ahead,weight in ((BODY_MIDDLE_CM,1.),(NOSE_CM,.3)):
            points=np.stack((x+ahead*np.sin(heading),z+ahead*np.cos(heading)),axis=-1).reshape(-1,2)
            away=_distances(points,path)[0].reshape(len(first),steps)
            away=np.where(points[:,1].reshape(len(first),steps)<path[0][1],0.,away)
            cost+=weight*((away/half_lane)**2+cfg.edge_weight*np.maximum(0,away-free)**2/half_lane**2).mean(axis=1)
        # A car that points away from a tight turn loses the dashes out of the picture, although
        # it is still in the lane. Lines that turn with the road keep them in view.
        cost+=cfg.view_weight*(np.maximum(0,np.abs(heading-self._heading(path,ds*np.arange(1,steps+1)))-cfg.view_lag)**2).mean(axis=1)
        cost+=cfg.effort*((second-first)/(high-low))**2
        # Never swing hard away from a turn that is in view, except to return to the dashes.
        bends,side=self._ahead(path);outward=-first*np.sign(bends)
        if abs(bends)>.35: cost+=100*np.maximum(0,outward-cfg.outward*(cfg.outward_cms/max(5.,self.speed))**2-.02*max(0.,side*np.sign(bends)-1.))
        best=int(np.argmin(cost));near=cost<=cost[best]+cfg.softness
        weight=np.exp(-(cost[near]-cost[best])/(cfg.softness/3))
        curvature=float((first[near]*weight).sum()/weight.sum());calm=self._calm(path)
        curvature+=calm*(self._aim(path)-curvature)
        return curvature,np.array([x[best,-1],z[best,-1]])

    @staticmethod
    def _heading(path,travelled):
        """Direction of the road beside the car after these distances."""
        step=np.diff(path,axis=0);length=np.linalg.norm(step,axis=1)
        middle=np.linalg.norm(path[0])+np.cumsum(length)-length/2
        return np.interp(travelled+BODY_MIDDLE_CM,middle,np.unwrap(np.arctan2(step[:,0],step[:,1])))

    def _aim(self,path):
        """Curvature of the arc to a point ahead: well damped, and gentler at a longer distance."""
        reach=self.config.aim_cm+self.config.aim_s*self.speed;away=np.linalg.norm(path,axis=1)
        grid=np.clip(reach*np.linspace(.7,1.2,6),away[0],away[-1])
        side=float(np.mean(np.interp(grid,away,path[:,0])*(reach/np.maximum(5.,grid))**2))
        side*=abs(side)/(abs(side)+self.config.soft_cm)
        return 2*side/reach**2

    def _calm(self,path):
        """1 while the car runs along a straight, 0 if the road clearly turns or the car still crosses it."""
        # The strongest turn in view: a left and a right turn after each other are no straight.
        step=np.diff(path,axis=0);heading=np.unwrap(np.arctan2(step[:,0],step[:,1]));heading=(heading[1:]+heading[:-1])/2 if len(heading)>1 else heading
        turn,side=float(np.ptp(heading)),self._ahead(path)[1];step=path[1]-path[0];crossing=abs(math.atan2(step[0],step[1]))/.3+abs(side)/3.5
        return float(np.clip(2-abs(turn)/.35,0,1)*np.clip(2-2*crossing,0,1))

    @staticmethod
    def _ahead(path):
        """Turn of the road over the path (rad, right positive) and the car's place right of it (cm)."""
        step=np.diff(path,axis=0);heading=np.unwrap(np.arctan2(step[:,0],step[:,1]))  # An end turn exceeds 180 degrees.
        ahead=step[0]/max(1e-9,float(np.linalg.norm(step[0])));turn=float(heading[-2:].mean()-heading[:2].mean())
        return turn,float(path[0][1]*ahead[0]-path[0][0]*ahead[1])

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
