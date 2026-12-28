"""Bounded, operator-supervised calibration pulses; never an autonomous driving path."""
from dataclasses import asdict,dataclass
import json
import multiprocessing as mp
from pathlib import Path
import time
import ipaddress

from .protocol import build_packet
from .transport import UdpTransport


@dataclass(frozen=True)
class ProbePlan:
    wheel: int=128
    throttle: int=128
    duration_s: float=.20
    watchdog_gap_s: float=0.

    def __post_init__(self):
        if type(self.wheel) is not int or not 64<=self.wheel<=192:
            raise ValueError('Secured-wheel steering probe must stay within starter range 64–192')
        if type(self.throttle) is not int or not 128<=self.throttle<=144:
            raise ValueError('Initial throttle probe is limited to neutral..neutral+16; no reverse')
        if not 0<self.duration_s<=.40 or not 0<=self.watchdog_gap_s<=.75:
            raise ValueError('Probe duration/gap exceeds supervised bench limits')


def _probe_worker(plan,endpoint,journal,report,stop):
    transport=None;events=[];error=None
    try:
        if journal:
            class JournalTransport:
                def send(self,data):
                    with Path(journal).open('a',encoding='utf-8') as file:
                        file.write(json.dumps({'time_ns':time.monotonic_ns(),'packet':data.hex()})+'\n')
                def close(self): pass
            transport=JournalTransport()
        else: transport=UdpTransport(endpoint,authorized=True,operator_present=True)
        parent=mp.parent_process()
        for phase,duration,packet in [('initial-neutral',.15,build_packet()),
                ('bounded-pulse',plan.duration_s,build_packet(plan.wheel,plan.throttle)),
                ('watchdog-no-transmissions',plan.watchdog_gap_s,None)]:
            events.append({'phase':phase,'time_ns':time.monotonic_ns()})
            if not journal:
                print({'initial-neutral':'שלב neutral', 'bounded-pulse':'שלב פולס קצוב',
                       'watchdog-no-transmissions':'שלב ללא שידור — צפה בעצירה'}[phase],flush=True)
            deadline=time.monotonic()+duration
            next_send=0.
            while time.monotonic()<deadline and not stop.is_set():
                if parent and not parent.is_alive(): stop.set();break
                if packet is not None and time.monotonic()>=next_send:
                    transport.send(packet);next_send=time.monotonic()+.05
                stop.wait(.005)
            if stop.is_set(): break
    except Exception as exc: error=f'{type(exc).__name__}: {exc}'
    finally:
        events.append({'phase':'best-effort-neutral','time_ns':time.monotonic_ns()})
        if not journal: print('חזרה ל־neutral; אם הגלגלים ממשיכים, כבה במתג.',flush=True)
        if transport:
            for _ in range(5):
                try: transport.send(build_packet())
                except Exception as exc: error=error or str(exc);break
                time.sleep(.025)
            transport.close()
        Path(report).write_text(json.dumps({'plan':asdict(plan),'events':events,'error':error,
            'transport_only_verified':error is None,'physical_stop_verified':False,
            'note':'Operator must observe actual wheels and stopping; UDP sends are not acknowledgments.'},indent=2),encoding='utf-8')


def run_probe(plan,report,*,endpoint=None,journal=None,authorized=False,secured_ack=''):
    if journal is None and (not authorized or secured_ack!='WHEELS SECURED; SWITCH READY'):
        raise PermissionError('Physical bench probe requires explicit authorization and secured wheels')
    if journal is None:
        address=ipaddress.ip_address(endpoint[0])
        if not address.is_private or address.is_loopback or address.is_multicast or address.is_unspecified or not 1<=endpoint[1]<=65535:
            raise ValueError('A known private car endpoint is required')
    report=Path(report);report.parent.mkdir(parents=True,exist_ok=True)
    context=mp.get_context('spawn');stop=context.Event()
    process=context.Process(target=_probe_worker,args=(plan,endpoint,str(journal) if journal else None,str(report),stop),name='bounded-bench-probe')
    process.start()
    try:
        process.join(5)
    except KeyboardInterrupt:
        stop.set();process.join(1)
    if process.is_alive():
        stop.set();process.join(1)
        if process.is_alive():
            process.terminate();process.join(1)
            raise RuntimeError('Probe process failed to stop; use the physical switch immediately')
    if not report.is_file(): raise RuntimeError('Probe report missing; physical state is unknown')
    return json.loads(report.read_text(encoding='utf-8'))
