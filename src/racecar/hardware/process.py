"""Spawned actuator supervision remains responsive if vision/native decoding blocks."""
from dataclasses import asdict,replace
import json
import multiprocessing as mp
from pathlib import Path
from queue import Empty,Full
import time

from ..models import DriveCommand,SafetyState
from .probe import STEERING_STEPS
from .safety import SafetySupervisor
from .transport import CalibratedActuator,UdpTransport,load_verified_profile

# Owner-approved throttle limits above 144. The packet field accepts 0-255 and the
# course's starter code drives forward at 192, so nothing beyond that exists here.
# Autonomous driving gets one only through the v2 profile, one step after a clean lap.
RACE_STEPS=(148,152,156,160,168,176,184,192)
# Blind floor-measurement runs stay below; higher steps only turn raised wheels.
FLOOR_STEPS=RACE_STEPS[:4]
FLOOR_STEP_LIMIT_S=1.6
STEERING_STEP_LIMIT_S=4.6  # A single floor run, at a steering step verified with raised wheels.


class JournalActuator:
    """Test-only actuator. Writes a local journal and never constructs a socket."""
    def __init__(self,path): self.path=Path(path)
    def apply(self,command):
        with self.path.open('a',encoding='utf-8') as file:
            file.write(json.dumps({'sent_ns':time.monotonic_ns(),**asdict(command)})+'\n')
    def close(self): pass


def _latest(queue,item):
    try: queue.put_nowait(item)
    except Full:
        try: queue.get_nowait()
        except Empty: pass
        try: queue.put_nowait(item)
        except Full: pass


def _worker(options,controls,commands,status,emergency,shutdown,ready):
    actuator=supervisor=None
    try:
        physical=options['mode']=='udp'
        if physical:
            _,calibration,endpoint=load_verified_profile(options['profile'])
            if options['floor_step'] is not None:
                calibration=replace(calibration,throttle_forward=options['floor_step'],throttle_limit=1.)
            if options['steering_step'] is not None:
                right=(options['steering_step']>128)==(calibration.steering_right>calibration.steering_center)
                calibration=replace(calibration,steering_limit=1.,
                                    **{'steering_right' if right else 'steering_left':options['steering_step']})
            actuator=CalibratedActuator(UdpTransport(endpoint,authorized=options['authorized'],
                                operator_present=options['operator_present']),calibration)
        else: actuator=JournalActuator(options['journal'])
        supervisor=SafetySupervisor(actuator,physical=physical,hardware_verified=physical,
                                    race_duration_s=options['race_duration_s'])
        ready.set();next_send=time.monotonic()
        parent=mp.parent_process()
        while not shutdown.wait(.005):
            if parent is not None and not parent.is_alive():
                supervisor.stop('parent-process-lost',fault=True);break
            if emergency.is_set(): supervisor.stop('operator-stop')
            while True:
                try: message=controls.get_nowait()
                except Empty: break
                if message=='arm': supervisor.arm(operator_confirmed=True)
                elif message=='clear-fault': supervisor.clear_fault(operator_confirmed=True)
                else: raise ValueError('Invalid supervisor control message')
            latest=None
            while True:
                try: latest=commands.get_nowait()
                except Empty: break
            if latest is not None and not emergency.is_set():
                command,received=latest
                if supervisor.state==SafetyState.ARMED: supervisor.start()
                supervisor.submit(command,received)
            now=time.monotonic()
            if now>=next_send:
                supervisor.tick();next_send=now+.05
                packet=getattr(actuator,'last_packet',None)
                _latest(status,{'state':supervisor.state.value,'reason':supervisor.reason,
                                'monotonic_ns':time.monotonic_ns(),
                                'transmitted_wheel_byte':packet[9] if packet else None,
                                'transmitted_throttle_byte':packet[10] if packet else None,
                                'transmitted_ns':getattr(actuator,'last_sent_ns',None)})
    except Exception as exc:
        if supervisor: supervisor.stop('supervisor-process-error',fault=True)
        _latest(status,{'state':'fault','reason':f'{type(exc).__name__}: {exc}'})
        ready.set()
    finally:
        if supervisor:
            supervisor.stop('supervisor-shutdown')
            # Best effort only. No network software can deliver neutral after
            # total link loss; the independently verified firmware watchdog matters.
            for _ in range(2):
                try: actuator.apply(DriveCommand.neutral(time.monotonic_ns()))
                except Exception: break
                time.sleep(.02)
            _latest(status,{'state':supervisor.state.value,'reason':supervisor.reason})
        if actuator: actuator.close()


class ActuatorProcess:
    def __init__(self,*,journal=None,profile=None,authorized=False,operator_present=False,
                 arm_ack='',race_duration_s=60,floor_step=None,steering_step=None):
        physical=profile is not None
        if floor_step is not None and (type(floor_step) is not int or floor_step not in RACE_STEPS or
                                       race_duration_s>FLOOR_STEP_LIMIT_S):
            raise ValueError('Steps above 144 are single approved values for at most one second of driving')
        steps={byte for side in STEERING_STEPS.values() for byte in side[1:]}
        if steering_step is not None and (type(steering_step) is not int or steering_step not in steps or
                                          race_duration_s>STEERING_STEP_LIMIT_S):
            raise ValueError('Wide steering steps are single approved values for one short floor run')
        if physical:
            if not authorized or not operator_present or arm_ack!='ARM REAL CAR':
                raise PermissionError('Physical process requires explicit authorization, presence and ARM REAL CAR')
            load_verified_profile(profile)  # Reject before constructing/spawning any transport.
        elif journal is None: raise ValueError('Select a test journal or explicitly authorized physical profile')
        self.context=mp.get_context('spawn')
        self.controls=self.context.Queue(maxsize=8)
        self.commands=self.context.Queue(maxsize=1)
        self.status=self.context.Queue(maxsize=4)
        self.emergency=self.context.Event();self.shutdown=self.context.Event();self.ready=self.context.Event()
        options={'mode':'udp' if physical else 'journal','profile':str(profile) if physical else None,
                 'journal':str(journal) if journal else None,'authorized':authorized,
                 'operator_present':operator_present,'race_duration_s':race_duration_s,
                 'floor_step':floor_step,'steering_step':steering_step}
        self.process=self.context.Process(target=_worker,args=(options,self.controls,self.commands,
                    self.status,self.emergency,self.shutdown,self.ready),name='actuator-supervisor')
        self.last_status={'state':'disarmed','reason':'not-started'}
        self.started=False

    def start(self):
        if self.started: raise RuntimeError('Supervisor process cannot be restarted automatically')
        self.started=True;self.process.start()
        if not self.ready.wait(8):
            self.close();raise TimeoutError('Actuator supervisor startup timed out')

    def snapshot(self):
        while True:
            try: self.last_status=self.status.get_nowait()
            except Empty: break
        if self.started and not self.process.is_alive() and not self.shutdown.is_set():
            return {'state':'fault','reason':'supervisor-process-exited'}
        return dict(self.last_status)

    def arm(self,*,operator_confirmed=False):
        if not operator_confirmed: raise PermissionError('Deliberate arming required')
        if not self.started or not self.process.is_alive(): raise RuntimeError('Supervisor is not running')
        self.emergency.clear();self.controls.put_nowait('arm')

    def clear_fault(self,*,operator_confirmed=False):
        if not operator_confirmed: raise PermissionError('Deliberate fault clearance required')
        self.controls.put_nowait('clear-fault')

    def submit(self,command,frame_received_ns):
        if not self.started or not self.process.is_alive(): raise RuntimeError('Supervisor is not running')
        _latest(self.commands,(command,frame_received_ns))

    def stop(self): self.emergency.set()

    def close(self):
        self.emergency.set();self.shutdown.set()
        if self.started:
            self.process.join(3)
            if self.process.is_alive():
                self.process.terminate();self.process.join(2)
                self.last_status={'state':'fault','reason':'forced-supervisor-termination; stopping not guaranteed'}
        for queue in (self.controls,self.commands,self.status):
            queue.cancel_join_thread();queue.close()
