"""One guided physical session, from the bench checks to laps at rising throttle steps.

The guide only orders the existing tools. Every hardware action still needs its typed
confirmation each time; finished measurements and cooling times survive a restart.
Prompts are plain English because CMD shows Hebrew reversed. Tests replace `Hardware`.
"""
from datetime import datetime
import json
from pathlib import Path
import time

from ..control.floor import SPEED_STEPS
from ..run_report import analyze
from .floor_run import CHECK_VALID_S,RAISED_ACK,FloorPlan,_recent,confirm_raised_stop,run_floor
from .probe import STEERING_STEPS,ProbePlan,run_probe
from .profile_v2 import STOP_CHECK_AGE_S,THROTTLES,build,change_speed,change_throttle,clean_lap_problem,save,speed_step
from .steering_steps import step_side
from .transport import load_verified_profile

SECURED='WHEELS SECURED; SWITCH READY'
MINIMUM_RIGHT=184       # Below it the end turns of Track 1 fail in simulation.
COOLING_S=300
SHORT_COOLING_S,SHORT_RUN_S=120,20.  # Fast loop: after a run shorter than this.
REUSE_S=24*3600         # Fast loop: how long passed checks count.
SLOW_MS=40.          # This check takes about 15-20 ms on the healthy laptop, 45 or more when throttled.
TARGET_LAPS,TARGET_S=4,60.
CAMERA='rtsp://172.16.11.1/live/ch00_1'
LINE='-'*64


class Leave(Exception):
    """Ends the guide with a message; running the command again resumes."""


class Hardware:
    """Everything that can reach the car, the browser or the processor counters."""
    PORT=8000

    def __init__(self,root): self.root=Path(root)

    def _report(self,folder,name): return self.root/'reports'/folder/f'{datetime.now():%Y%m%d_%H%M%S}_{name}.json'

    def processor(self):
        """(processor speed in % or None, milliseconds per camera picture)."""
        import subprocess
        command="(Get-Counter '\\Processor Information(_Total)\\% Processor Performance' -MaxSamples 2).CounterSamples.CookedValue"
        try: counter=subprocess.Popen(['powershell','-NoProfile','-Command',command],stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,text=True)
        except OSError: counter=None
        import cv2
        import numpy as np
        from ..control.floor import FloorController
        from ..perception.vision import RoadPerception
        from ..simulation.world import TrackWorld
        cv2.setNumThreads(1);world,vision,controller=TrackWorld(),RoadPerception(),FloorController();spent=[]
        np.seterr(invalid='ignore')  # The drawn floor has no texture to measure motion on.
        until=time.perf_counter()+4;i=0
        while time.perf_counter()<until:
            image=world.camera();world.step(0.,.3,.05);begin=time.perf_counter()
            controller.plan(vision.process(image,i,i*.05),1_000_000_000+i*50_000_000);spent.append(time.perf_counter()-begin);i+=1
        speed=None
        if counter:
            try: speed=max(float(v.replace(',','.')) for v in counter.communicate(timeout=10)[0].split())
            except (ValueError,subprocess.TimeoutExpired): counter.kill()
        return speed,float(np.median(spent))*1000

    def probe(self,plan,endpoint,stop_after_s=None):
        return run_probe(plan,self._report('hardware_probes',f'w{plan.wheel}_t{plan.throttle}'),endpoint=endpoint,authorized=True,
                         secured_ack=SECURED,stop_after_s=stop_after_s)

    def raised_stop(self,byte,profile,saw_stop):
        report=self._report('floor_runs',f'raised_w128_t{byte}')
        run_floor(FloorPlan(128,byte,1.,byte>144),report,profile=profile,floor_ack=RAISED_ACK,arm_ack='ARM REAL CAR',raised_stop_check=True)
        return confirm_raised_stop(report,saw_stop())

    def dashboard_open(self):
        import socket
        with socket.socket() as probe:
            probe.settimeout(.5);return probe.connect_ex(('127.0.0.1',self.PORT))==0

    def race(self,profile):
        """Serve the dashboard until one physical run ended; returns its recording or None."""
        import threading
        import webbrowser
        import uvicorn
        from ..runtime import request_full_speed
        from ..web.app import create_app
        request_full_speed()
        app=create_app(self.root,camera_source=CAMERA,allow_network=True,physical_profile=profile,allow_motors=True,operator_present=True)
        runtime=app.state.runtime
        server=uvicorn.Server(uvicorn.Config(app,host='127.0.0.1',port=self.PORT,log_level='warning',timeout_graceful_shutdown=2))
        thread=threading.Thread(target=server.run,daemon=True);thread.start()
        try:
            while not server.started:
                if not thread.is_alive(): raise RuntimeError('The dashboard did not start')
                time.sleep(.1)
            webbrowser.open(f'http://127.0.0.1:{self.PORT}/?race=1')
            seen=False
            while True:
                time.sleep(.3);state=runtime.snapshot();worker=runtime.worker
                if state.get('mode')=='physical-race': seen=True
                if seen and state.get('mode')=='physical-race' and state['stage'] in {'finished','fault'} and not (worker and worker.is_alive()): break
            session=state.get('session_id');folder=self.root/'recordings'/session if session else None
            return folder if folder and (folder/'session.json').is_file() else None
        finally:
            runtime.shutdown()  # Stops a run first, also after Ctrl+C.
            server.should_exit=True;thread.join(10)


def advice(run,limit):
    """('clean?' | 'left' | 'repeat', reason) from the onboard measurements alone."""
    error=run['error'] or ''
    if 'loss of reliable track' in error: return 'left','The track was lost, so the car probably left the lane.'
    if 'does not move' in error: return 'repeat','The car did not move at full allowed throttle. Charge the battery and check the wheels.'
    if error: return 'repeat','Technical stop, not a driving mistake: '+error
    if run['distance_cm']<10: return 'repeat','The car did not drive.'
    if run['throttle_limit']!=limit: return 'repeat',f"This run used throttle limit {run['throttle_limit']}, not {limit}. Set Maximum throttle to 100%."
    if not run['laps']: return 'repeat','No full lap was measured.'
    return 'clean?',''


def describe(run):
    show=lambda value,unit='':'unknown' if value is None else f'{value}{unit}'
    lines=[f"Recording:        {run['session']}",f"Throttle limit:   {show(run['throttle_limit'])}",
           f"Full laps:        {run['laps']}",'Lap times:        '+(', '.join(f'{t} s' for t in run['lap_times_s']) or 'none')]
    if run['four_laps_s']: lines.append(f"Best 4 laps:      {run['four_laps_s']} s (target: {TARGET_S:.0f} s)")
    lines+=[f"Distance, time:   {run['distance_cm']} cm in {run['seconds']} s",f"Average speed:    {run['average_cm_s']} cm/s",
            f"Straights, turns: {show(run['straight_cm_s'],' cm/s')}, {show(run['turn_cm_s'],' cm/s')}",
            f"Tightest radius:  right {show(run['right_radius_cm'],' cm')}, left {show(run['left_radius_cm'],' cm')}",
            f"Smallest margin:  {show(run['margin_cm'],' cm')} from the car to a lane line (estimate, about 1 cm)",
            f"Why it stopped:   {run['error'] or ('60 s time limit' if run['seconds']>57 else 'STOP')}"]
    if (run['processing_ms'] or 0)>25: lines.append(f"WARNING: {run['processing_ms']} ms per picture is slow. Close programs, use the original charger.")
    if run['reliable_share']<.85: lines.append('WARNING: the floor was often unreadable; do not trust these lap times.')
    return '\n'.join(lines)


class Guide:
    def __init__(self,root,hardware=None,*,ask=input,say=print,sleep=time.sleep,clock=time.time):
        self.root=Path(root);self.hardware=hardware or Hardware(root)
        self.prompt,self.say,self.sleep,self.clock=ask,say,sleep,clock
        self.original,self.profile=(self.root/'local'/f'hardware-working-car{v}.json' for v in ('','-v2'))
        self.steps,self.floor=self.root/'reports/steering_steps',self.root/'reports/floor_runs'
        self.folder=self.root/'reports/race_session';self.file=self.folder/'state.json'
        try: self.state=json.loads(self.file.read_text(encoding='utf-8'))
        except (OSError,ValueError): self.state={}

    # Small helpers
    def keep(self,**values):
        self.state.update(values);self.folder.mkdir(parents=True,exist_ok=True)
        fresh=self.file.with_suffix('.new');fresh.write_text(json.dumps(self.state,indent=2),encoding='utf-8');fresh.replace(self.file)

    def ask(self,text):
        answer=self.prompt(text).strip()
        if answer.upper()=='QUIT': raise Leave('Stopped. Run the same command to continue from here.')
        return answer

    def confirm(self,word,text=''):
        """The exact words, or nothing is sent."""
        if self.ask(f'{text}Type {word} : ')!=word: raise Leave('Not confirmed, so nothing was sent. Run the same command to continue.')

    def title(self,text): self.say(f'\n{LINE}\n{text}\n{LINE}')

    def log(self,text):
        self.folder.mkdir(parents=True,exist_ok=True)
        with (self.folder/'summary.txt').open('a',encoding='utf-8') as file: file.write(f'[{datetime.now():%Y-%m-%d %H:%M}]\n{text}\n\n')

    def pending(self):
        """A step chosen before the list of steps changed becomes the next one of today."""
        limit=self.limit()
        if self.state.get('raise_to') and self.state['raise_to'] not in THROTTLES:
            self.keep(raise_to=next((byte for byte in THROTTLES if byte>limit),None))
        return self.state.get('raise_to')

    def limit(self): return load_verified_profile(self.profile)[1].throttle_forward

    def cool(self,start=False):
        if start: self.keep(cooling_until=self.clock()+COOLING_S)
        left=self.state.get('cooling_until',0)-self.clock()
        if left<=0: return
        self.title('COOLING BREAK. Switch the car OFF now.')
        while (left:=self.state['cooling_until']-self.clock())>0:
            self.say(f'  {int(left//60)}:{int(left%60):02d} left');self.sleep(min(60,left))
        self.ask('Switch the car ON, reconnect its WiFi, then press Enter: ')

    # The steps, in order
    def run(self):
        try: self.session()
        except (Leave,KeyboardInterrupt) as end:
            self.say(f"\n{end if isinstance(end,Leave) else 'Stopped. Run the same command to continue.'}")
            self.say('If any wheel is still turning, use the switch on the car.')
        except (OSError,ValueError,PermissionError,RuntimeError) as error:
            self.say(f'\nSTOPPED: {error}\nIf any wheel is still turning, use the switch on the car. Then run the same command again.')

    def session(self):
        self.title('RACE SESSION. Type QUIT at any question to stop. It resumes later.')
        self.processor();self.connect();self.cool();self.bench();self.steering();self.first_profile()
        if self.pending(): self.raise_step()
        while True: self.race_once();self.bench()

    def processor(self):
        for _ in range(2):  # A program that just started may disturb one measurement.
            self.say('Checking the processor (about 6 seconds)...');speed,ms=self.hardware.processor()
            self.say(f"Processor speed {'unknown' if speed is None else f'{speed:.0f}%'}, {ms:.0f} ms per picture.")
            if (speed is None or speed>=50) and ms<=SLOW_MS: return
        raise Leave('The laptop is too slow to drive safely. Close games, Chrome and other programs, use the\n'
                    'original charger, let it cool or restart it. Then run the same command.')

    def connect(self):
        if self.hardware.dashboard_open(): raise Leave('Another dashboard is already open. Close its window (Ctrl+C), then run the same command.')
        self.title('CONNECT')
        self.say('1. Close VLC, the phone app of the car and other programs.\n2. Switch the car ON and connect the laptop to its WiFi.\n'
                 '3. Keep one hand near the switch under the car, always.')
        self.ask('Press Enter when connected: ')

    def endpoint(self):
        _,_,endpoint=load_verified_profile(self.original);return endpoint

    def bench(self):
        now=self.clock()
        if now-self.state.get('bench_ok',0)<CHECK_VALID_S:
            self.say(f"Neutral and STOP checks passed at {datetime.fromtimestamp(self.state['bench_ok']):%H:%M}; still valid.");return
        self.title('NEUTRAL AND STOP CHECK. Wheels RAISED, car held firmly.')
        self.confirm(SECURED)
        if error:=self.hardware.probe(ProbePlan(),self.endpoint()).get('error'): raise Leave(f'Sending failed: {error}. Check the WiFi.')
        if self.ask('Did all wheels stay still? Type STILL if yes: ')!='STILL': raise Leave('Neutral check NOT passed. Switch the car off and send me what you saw.')
        self.confirm('NEUTRAL VERIFIED','Next: a short pulse at 144 with an automatic STOP. ')
        if error:=self.hardware.probe(ProbePlan(128,144,.4),self.endpoint(),.2).get('error'): raise Leave(f'Sending failed: {error}. Check the WiFi.')
        if self.ask('Did the wheels turn and then stop at once? Type STOPPED if yes: ')!='STOPPED':
            raise Leave('STOP check NOT passed. Switch the car off and do not drive.')
        self.keep(bench_ok=self.clock())

    def side(self,side):
        """Newest finished check of one side; an interrupted one does not count."""
        found=[]
        for path in self.steps.glob(f'*_{side}.json'):
            try: found.append(json.loads(path.read_text(encoding='utf-8')))
            except (OSError,ValueError): continue
        newest=max(found,key=lambda r:r.get('finished_unix_s',0),default=None)
        return newest if newest and newest.get('ended') in {'no-extra-angle','buzzing-strain-or-heat','all-steps-turned-farther'} else None

    def check_side(self,side):
        self.title(f'STEERING STEPS {side.upper()}. Wheels RAISED. The motor stays off.')
        self.say('Each step shows the previous position and then the new one. Watch the front wheels from above.\n'
                 '  FARTHER = the wheels turned a little more\n  SAME    = no extra angle, or you are not sure\n  PROBLEM = buzzing, strain, heat or smell')
        self.confirm(SECURED);self.confirm('NEUTRAL VERIFIED')

        def confirm(byte):
            extra=' (beyond the course range: any doubt = PROBLEM)' if byte>192 else ''
            return self.ask(f'\nNext step {byte}{extra}. Type {byte} to send it: ')==str(byte)

        endpoint=self.endpoint()
        result=step_side(side,self.steps/f'{datetime.now():%Y%m%d_%H%M%S}_{side}.json',confirm=confirm,
                         observe=lambda byte:self.ask('FARTHER, SAME or PROBLEM? ').upper(),
                         probe=lambda plan:self.hardware.probe(plan,endpoint))
        self.log(f"Steering {side}: limit {result['verified_limit']}, ended {result['ended']}")
        if not self.side(side): raise Leave(f"This side is not finished ({result['ended']}). Run the same command to repeat it.")
        self.say(f"\nVerified limit {side}: {result['verified_limit']}")

    def steering(self):
        measured=False
        for side in ('right','left'):
            if not self.side(side): self.check_side(side);measured=True
            limit=self.side(side)['verified_limit']
            if side=='right' and limit<MINIMUM_RIGHT:
                self.title(f'STOP HERE. Right steering limit is {limit}, but the end turns need {MINIMUM_RIGHT}.')
                self.say(f'Do not try laps. Send me this line:\n  right limit {limit}, ended: {self.side(side)["ended"]}')
                if self.ask('Type REPEAT RIGHT only if you made a mistake in the check, or press Enter to finish: ')!='REPEAT RIGHT':
                    raise Leave('Finished for now. Switch the car off.')
                self.check_side('right')
                if self.side('right')['verified_limit']<MINIMUM_RIGHT: raise Leave('Still too low. Send me the result and switch the car off.')
        self.say(f"Steering limits: left {self.side('left')['verified_limit']}, right {self.side('right')['verified_limit']}.")
        if measured: self.cool(start=True)

    def first_profile(self):
        ends=[self.side(side)['verified_limit'] for side in ('left','right')]
        if self.profile.is_file():
            _,calibration,_=load_verified_profile(self.profile)
            if [calibration.steering_left,calibration.steering_right]==ends:
                self.say(f'Using the v2 profile, throttle limit {calibration.throttle_forward}.');return
        self.title('NEW V2 PROFILE');self.say(f'Steering left {ends[0]}, right {ends[1]}. Throttle limit 144. The original profile stays unchanged.')
        self.confirm('I CHECKED THIS')
        save(build(json.loads(self.original.read_text(encoding='utf-8-sig')),self.steps),self.profile);self.say('Saved.')

    def stop_check(self,byte):
        self.title(f'STOP CHECK AT {byte}. Wheels RAISED, car held firmly.')
        self.say('The motor runs for half a second and STOP is sent automatically.')
        self.confirm(RAISED_ACK);self.confirm('ARM REAL CAR')
        saw=lambda:self.ask('Did the wheels turn and then stop at once? Type STOPPED if yes: ')=='STOPPED'
        return self.hardware.raised_stop(byte,self.original,saw)

    def race_once(self):
        limit=self.limit();self.title(f'RUN AT THROTTLE LIMIT {limit}')
        self.say('1. Wheels clean. Put the car on the DASHED line at the start of the long straight,\n'
                 '   right after the turn, parallel to the line. The canvas centre is on its RIGHT.\n'
                 '2. Phone above the canvas, all four corners visible. Start filming.\n'
                 '3. The browser opens. Everything is set: physical race, 100%, 60 seconds, recording on.\n'
                 '   Do not change it. Type ARM REAL CAR there and press the start button.\n'
                 '4. STOP button or Escape at once if a wheel crosses a solid line, or on smell, heat or noise.\n'
                 '   Otherwise let it drive the full 60 seconds.')
        self.confirm('PREVIEW','Camera connection. ');self.confirm('ARM REAL CAR','You are beside the car, STOP works, the area is clear. ')
        if self.hardware.dashboard_open(): raise Leave('Another dashboard is already open. Close it first.')
        self.say('Waiting for the run in the browser. Ctrl+C here also stops the car.')
        self.keep(cooling_until=self.clock()+COOLING_S)  # Also when this window is closed during the run.
        session=self.hardware.race(self.profile);self.keep(cooling_until=self.clock()+COOLING_S)
        if self.ask('Look at the car. Type CAR STOPPED when it stands still: ')!='CAR STOPPED': raise Leave('Use the switch under the car NOW.')
        if session is None: self.say('No recording was made, so this run does not count.')
        else: self.after(Path(session),limit)
        self.cool()

    def after(self,session,limit):
        run=analyze(session);text=describe(run);self.title('RESULT');self.say(text);self.log(text)
        verdict,why=advice(run,limit)
        if verdict=='clean?':
            if run['margin_cm'] is not None and run['margin_cm']<0: self.say('The estimate says a line was touched. Check the phone video before you answer.')
            answer=self.ask('Did the WHOLE car stay between the solid lines? Type CLEAN LAP or LEFT LANE: ').upper()
            if answer=='CLEAN LAP' and not (problem:=clean_lap_problem(session,limit)): return self.clean(run,limit)
            if answer=='CLEAN LAP': verdict,why='repeat',problem
            elif answer=='LEFT LANE': verdict,why='left','You saw the car leave the lane.'
            else: verdict,why='repeat','No clear answer, so this does not count as a clean lap.'
        self.say('\n'+why)
        if verdict=='left':
            self.keep(left=[*self.state.get('left',[]),limit]);index=THROTTLES.index(limit)
            if index==0:
                if self.state['left'].count(144)>=2: raise Leave(f'Two failures at 144. Stop here and send me {self.folder/"summary.txt"}. Switch the car off.')
                self.say('NEXT: one more try at 144.');return
            lower=THROTTLES[index-1]
            if self.ask(f'NEXT: go back to {lower}. Type LOWER {lower}, or press Enter to repeat {limit}: ').upper()==f'LOWER {lower}': self.change(lower)
        else: self.say(f'NEXT: repeat at {limit}.')

    def clean(self,run,limit):
        self.log(f'Clean at {limit}.')
        if run['four_laps_s'] and run['four_laps_s']<=TARGET_S:
            self.title('TARGET REACHED: 4 clean laps in 60 seconds. Switch the car off.')
            self.say('Copy the phone video of this run to reports\\phone\\laps and run:\n'
                     f"  scripts\\combine_videos.cmd recordings\\{run['session']} reports\\phone\\laps\\FILE.MOV")
            raise Leave('Done.')
        index=THROTTLES.index(limit)
        if index+1==len(THROTTLES): self.say('This is the highest approved step. NEXT: repeat it.');return
        higher=THROTTLES[index+1]
        if higher in self.state.get('left',[]): self.say(f'Note: the car already left the lane at {higher}.')
        if self.ask(f'NEXT: raise the limit to {higher}, after the break and a STOP check. Type RAISE {higher}, or press Enter to repeat {limit}: ').upper()!=f'RAISE {higher}': return
        self.keep(raise_to=higher,clean_session=run['session']);self.raise_step()

    def raise_step(self):
        """Break, raised STOP check and new limit; also resumed after an interruption."""
        higher=self.state['raise_to'];self.cool()
        if not self.stop_check(higher):
            self.keep(raise_to=None);raise Leave(f'STOP check at {higher} NOT passed. The limit was not raised. Switch the car off.')
        self.change(higher,self.root/'recordings'/self.state['clean_session']);self.keep(raise_to=None)

    def change(self,byte,session=None):
        save(change_throttle(json.loads(self.profile.read_text(encoding='utf-8')),byte,self.floor,session),self.profile)
        self.say(f'Throttle limit is now {byte}.');self.log(f'Limit changed to {byte}.')


class FastGuide(Guide):
    """Laps only, with the saved v2 profile and the checks that already passed.

    One confirmation here and ARM REAL CAR in the browser start each run. Raising the
    limit still needs a clean lap and one raised STOP check for each new value. At the
    highest limit, a clean lap opens the next target speed instead.
    """
    def session(self):
        self.title('FAST LAPS. Type QUIT at any question to stop.')
        if not self.profile.is_file() or not 0<=self.clock()-self.state.get('bench_ok',0)<=REUSE_S:
            raise Leave('No v2 profile, or no neutral and STOP check in the last 24 hours. Run scripts\\race_session.cmd first.')
        if self.hardware.dashboard_open(): raise Leave('Another dashboard is already open. Close its window (Ctrl+C), then run the same command.')
        while True:
            self.cool()
            if self.pending(): self.raise_step()
            self.race_once()

    def cool(self,start=False):
        left=self.state.get('cooling_until',0)-self.clock()
        if left<=0: return
        self.title('COOLING BREAK. Switch the car OFF now.')
        while (left:=self.state['cooling_until']-self.clock())>0:
            self.say(f'  {int(left//60)}:{int(left%60):02d} left');self.sleep(min(30,left))

    def race_once(self):
        limit=self.limit();self.title(f'RUN AT THROTTLE LIMIT {limit}'+(f', TARGET {self.speeds()}' if limit==THROTTLES[-1] else ''))
        self.say('Car ON, laptop on its WiFi, car on the dashed line, phone filming, hand near the switch.\n'
                 'In the browser: type ARM REAL CAR and press the start button. STOP or Escape stops the car.')
        while self.ask('Type START : ').upper()!='START': self.say('Nothing was sent.')
        self.keep(cooling_until=self.clock()+COOLING_S)  # Also when this window is closed during the run.
        session=self.hardware.race(self.profile);self.keep(cooling_until=self.clock()+COOLING_S)
        self.say('\nIf any wheel is still turning, use the switch under the car NOW.')
        if session is None: self.say('No recording was made, so this run does not count.')
        else: self.after(Path(session),limit)

    def after(self,session,limit):
        try: run=analyze(session)
        except ValueError as error:  # The run ended before the motor was armed.
            self.keep(cooling_until=self.clock()+SHORT_COOLING_S);self.say(f'The car did not start: {error}');return
        if run['seconds']<SHORT_RUN_S: self.keep(cooling_until=self.clock()+SHORT_COOLING_S)
        text=describe(run);self.title('RESULT');self.say(text);self.log(text)
        verdict,why=advice(run,limit);clean=self.state.get('clean',{});index=THROTTLES.index(limit)
        top=limit==THROTTLES[-1];speed=SPEED_STEPS.index(self.step());key=f'{limit}@{SPEED_STEPS[speed][0]}' if top else str(limit)
        if why: self.say('\n'+why)
        if not (problem:=clean_lap_problem(session,limit)):
            if run['four_laps_s'] and run['four_laps_s']<=TARGET_S: self.say('\nMEASURED: 4 laps within 60 seconds. If the phone video shows them clean, you are done: type QUIT.')
            if (run['margin_cm'] or 0)<0: self.say('\nThe estimate says a line was touched. Check the phone video before you answer.')
            if self.ask('\nDid the WHOLE car stay between the solid lines? Y or N: ').upper()=='Y':
                clean={**clean,key:run['session']};self.keep(clean=clean);self.log(f'Clean at {key}.')
        if top: return self.choose_speed(speed,clean.get(key))
        choices={'S':limit}
        if index: choices['P']=THROTTLES[index-1]
        if index+1<len(THROTTLES) and str(limit) in clean: choices['N']=THROTTLES[index+1]
        names={'S':'same throttle','P':'previous step','N':'next step'}
        self.say('\n'+'\n'.join(f'  {key} = {names[key]} ({byte})' for key,byte in choices.items()))
        if 'N' not in choices and index+1<len(THROTTLES): self.say(f'  The next step opens after a clean lap at {limit}.')
        choice=self.ask('Your choice (Enter = same): ').upper()
        if choice=='P' and 'P' in choices: self.change(choices['P'])
        elif choice=='N' and 'N' in choices: self.keep(raise_to=choices['N'],clean_session=clean[str(limit)])

    def step(self): return speed_step(json.loads(self.profile.read_text(encoding='utf-8')))

    def speeds(self): return '{} cm/s STRAIGHT, {} IN TURNS'.format(*self.step())

    def choose_speed(self,index,recording):
        """The throttle limit stays; only the target speed changes, one step after a clean lap."""
        lines=[f'  S = same speed {SPEED_STEPS[index]}',f'  P = slower {SPEED_STEPS[index-1]}' if index else f'  P = throttle limit {THROTTLES[-2]}']
        higher=SPEED_STEPS[index+1] if index+1<len(SPEED_STEPS) else None
        if higher: lines.append(f'  N = faster {higher}' if recording else f'  Faster {higher} opens after a clean lap at this speed.')
        self.say('\nTarget speed, cm/s on (straights, turns):\n'+'\n'.join(lines))
        choice=self.ask('Your choice (Enter = same): ').upper()
        if choice=='P' and not index: return self.change(THROTTLES[-2])
        if choice=='P': step,recording=SPEED_STEPS[index-1],None
        elif choice=='N' and higher and recording: step=higher
        else: return
        save(change_speed(json.loads(self.profile.read_text(encoding='utf-8')),step,recording and self.root/'recordings'/recording),self.profile)
        self.say(f'Target speed is now {self.speeds()}.');self.log(f'Target speed changed to {step}.')

    def raise_step(self):
        higher=self.state['raise_to'];recording=self.root/'recordings'/self.state['clean_session']
        checked=_recent(self.floor,lambda r:r.get('raised_stop_check') and r.get('operator_saw_stop') is True
                        and r['plan']['throttle']==higher,STOP_CHECK_AGE_S)
        if not checked:
            self.say('Switch the car ON and connect the laptop to its WiFi.')
            if not self.stop_check(higher):
                self.keep(raise_to=None);raise Leave(f'STOP check at {higher} NOT passed. The limit was not raised. Switch the car off.')
        self.change(higher,recording);self.keep(raise_to=None)
