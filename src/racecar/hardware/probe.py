"""Bounded, operator-supervised calibration pulses; never an autonomous driving path."""
from dataclasses import asdict,dataclass
import json
import multiprocessing as mp
from pathlib import Path
import time
import ipaddress
import os
import subprocess
import threading

from .protocol import build_packet
from .transport import UdpTransport

# Owner-approved raised-wheel steering steps, motor always neutral. The packet field
# accepts 0-255. The course's starter code calls 64 and 192 "full lock"; 200 and 208
# are beyond it, so they are only reachable while each step still turned farther.
STEERING_STEPS={'right':(160,168,176,184,192,200,208),'left':(96,88,80,72,64)}


@dataclass(frozen=True)
class ProbePlan:
    wheel: int=128
    throttle: int=128
    duration_s: float=.20
    watchdog_gap_s: float=0.
    previous_wheel: int|None=None  # Steering step: show this byte first, then `wheel`.

    def __post_init__(self):
        if self.previous_wheel is not None:
            pairs={pair for steps in STEERING_STEPS.values() for pair in zip(steps,steps[1:])}
            if (self.previous_wheel,self.wheel) not in pairs: raise ValueError('Only the next approved steering step exists')
            if self.throttle!=128 or self.watchdog_gap_s or not 0<self.duration_s<=.8:
                raise ValueError('Steering steps keep the motor neutral and last at most 0.8 s')
            return
        if type(self.wheel) is not int or not 64<=self.wheel<=192:
            raise ValueError('Secured-wheel steering probe must stay within starter range 64–192')
        if type(self.throttle) is not int or not 128<=self.throttle<=144:
            raise ValueError('Initial throttle probe is limited to neutral..neutral+16; no reverse')
        if not 0<self.duration_s<=.40 or not 0<=self.watchdog_gap_s<=.75:
            raise ValueError('Probe duration/gap exceeds supervised bench limits')


def _disconnect_wifi():
    """Operator-opted-in disconnect only; no adapter/security configuration changes."""
    if os.name!='nt': raise RuntimeError('WiFi link-loss check requires Windows')
    completed=subprocess.run(['netsh','wlan','disconnect'],capture_output=True,timeout=.7,
                             creationflags=subprocess.CREATE_NO_WINDOW)
    if completed.returncode: raise RuntimeError('netsh did not confirm WiFi disconnection')


def _probe_worker(plan,endpoint,journal,report,stop,stop_after_s=None,disconnect_wifi=False):
    transport=None;events=[];error=None;timer=None;wifi_thread=None;wifi_result={}
    def request_stop():
        events.append({'phase':'operator-stop-request','time_ns':time.monotonic_ns()})
        if not journal: print('Automatic STOP sent now: watch the wheels.',flush=True)
        stop.set()
    def lose_link():
        events.append({'phase':'wifi-disconnect-request','time_ns':time.monotonic_ns()})
        try:
            _disconnect_wifi()
            wifi_result.update(command_succeeded=True,completed_ns=time.monotonic_ns())
            print('WiFi disconnected: watch the wheels stop. It does not reconnect by itself.',flush=True)
        except Exception as exc:
            wifi_result.update(command_succeeded=False,error=str(exc),completed_ns=time.monotonic_ns())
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
        before=([] if plan.previous_wheel is None else
                [('previous-step',plan.duration_s,build_packet(plan.previous_wheel,128))])
        for phase,duration,packet in [('initial-neutral',.15,build_packet()),*before,
                ('bounded-pulse',plan.duration_s,build_packet(plan.wheel,plan.throttle)),
                ('watchdog-no-transmissions',plan.watchdog_gap_s,None)]:
            events.append({'phase':phase,'time_ns':time.monotonic_ns()})
            if not journal:
                print({'initial-neutral':'neutral','previous-step':'previous step','bounded-pulse':'new step / short pulse',
                       'watchdog-no-transmissions':'nothing is sent now: watch the wheels stop'}[phase],flush=True)
            deadline=time.monotonic()+duration
            next_send=0.
            while time.monotonic()<deadline and not stop.is_set():
                if parent and not parent.is_alive(): stop.set();break
                if packet is not None and time.monotonic()>=next_send:
                    transport.send(packet);next_send=time.monotonic()+.05
                    if phase=='bounded-pulse' and timer is None:
                        if stop_after_s is not None:
                            timer=threading.Timer(stop_after_s,request_stop);timer.start()
                        elif disconnect_wifi:
                            # Give the first confirmed bounded packet a chance to
                            # produce visible wheel motion before requesting loss.
                            wifi_thread=threading.Timer(.10,lose_link)
                            timer=wifi_thread;wifi_thread.start()
                stop.wait(.005)
            if stop.is_set(): break
    except Exception as exc: error=f'{type(exc).__name__}: {exc}'
    finally:
        if timer: timer.cancel()
        events.append({'phase':'best-effort-neutral','time_ns':time.monotonic_ns()})
        fallback_ns=events[-1]['time_ns']
        if not journal: print('Back to neutral. If the wheels keep turning, use the switch on the car.',flush=True)
        if transport:
            for _ in range(5):
                try: transport.send(build_packet())
                except Exception as exc: error=error or str(exc);break
                time.sleep(.025)
            transport.close()
        if wifi_thread: wifi_thread.join(1)
        if disconnect_wifi:
            wifi_result['completed_before_fallback']=bool(wifi_result.get('command_succeeded') and
                                                          wifi_result['completed_ns']<fallback_ns)
        Path(report).write_text(json.dumps({'plan':asdict(plan),'events':events,'error':error,
            'stop_after_s':stop_after_s,'wifi_disconnect':wifi_result if disconnect_wifi else None,
            'transport_only_verified':error is None,'physical_stop_verified':False,
            'note':'Operator must observe actual wheels and stopping; UDP sends are not acknowledgments.'},indent=2),encoding='utf-8')


def run_probe(plan,report,*,endpoint=None,journal=None,authorized=False,secured_ack='',
              stop_after_s=None,disconnect_wifi=False):
    if stop_after_s is not None and not 0<stop_after_s<plan.duration_s:
        raise ValueError('Stop check must interrupt inside the existing bounded pulse')
    if disconnect_wifi and (journal is not None or stop_after_s is not None):
        raise ValueError('Link-loss and STOP checks must run separately; no WiFi changes in journal tests')
    if journal is None and (not authorized or secured_ack!='WHEELS SECURED; SWITCH READY'):
        raise PermissionError('Physical bench probe requires explicit authorization and secured wheels')
    if journal is None:
        address=ipaddress.ip_address(endpoint[0])
        if not address.is_private or address.is_loopback or address.is_multicast or address.is_unspecified or not 1<=endpoint[1]<=65535:
            raise ValueError('A known private car endpoint is required')
    report=Path(report);report.parent.mkdir(parents=True,exist_ok=True)
    context=mp.get_context('spawn');stop=context.Event()
    process=context.Process(target=_probe_worker,args=(plan,endpoint,str(journal) if journal else None,str(report),stop,
                                                      stop_after_s,disconnect_wifi),name='bounded-bench-probe')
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
