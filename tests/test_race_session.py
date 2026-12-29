"""The guided session with mocked hardware. Nothing here can reach a car."""
import json
import math
from pathlib import Path
import time

import pytest

from racecar.hardware import race_session
from racecar.hardware.race_session import COOLING_S,RAISED_ACK,SECURED,FastGuide,Guide,Hardware,advice
from racecar.hardware.transport import load_verified_profile
from racecar.run_report import analyze
from test_steering_steps import ORIGINAL

BENCH=['',SECURED,'STILL','NEUTRAL VERIFIED','STOPPED']
RUN=['PREVIEW','ARM REAL CAR','CAR STOPPED']


def recording(folder,limit=144,laps=1.2,speed=14.,error=None,offset=0.,name='20270101_000000_00000001'):
    """Diagnostics of a car on a stadium-shaped lap: two 90 cm straights, two 25 cm turns."""
    folder=Path(folder)/name;folder.mkdir(parents=True);lap=180+2*math.pi*25;way=0.;rows=[]
    while way<laps*lap:
        at=way%lap;step=speed*.04;bend=1/25 if 90<=at<90+math.pi*25 or at>=180+math.pi*25 else 0.
        # Dashes 13-22 cm ahead of the axle on a road with this bend.
        center=[]
        for z in (13.,15,17,19,21):
            below=253/640*3.35/(z-6);center.append([.5+(offset+bend*z*z/2)*below/3.35,.595+below*16/9])
        rows.append({'phase':'running','evidence_source_frame':len(rows),'state':'measured','center':center,'processing_ms':15.,
            'evidence':{'motion':{'forward_cm':step,'yaw_rad':step*bend,'dt_s':.04,'reliable':True},'horizon':.595,'half_lane_cm':5.6,
                        'last_udp_send':{'transmitted_throttle_byte':limit}}});way+=step
    config={'throttle_dead':4.,'throttle_span':float(limit-132),'max_throttle':1.}
    (folder/'session.json').write_text(json.dumps({'session_id':name,'error':None,'metadata':{'mode':'physical-race','controller':config,'run_error':error}}))
    (folder/'diagnostics.jsonl').write_text('\n'.join(map(json.dumps,rows)));return folder


def test_report_counts_laps_and_measures_speed_radius_and_margin(tmp_path):
    run=analyze(recording(tmp_path,laps=4.2,speed=25.));lap=(180+2*math.pi*25)/25
    assert run['laps']==4 and run['four_laps_s']==pytest.approx(4*lap,abs=1.) and run['throttle_limit']==144
    assert run['average_cm_s']==pytest.approx(25,rel=.05) and run['right_radius_cm']==pytest.approx(25,abs=2)
    assert run['left_radius_cm'] is None
    # On the straight only: this simple road jumps into its turns.
    middle,aside=(analyze(recording(tmp_path,laps=.25,offset=o,name=f'o{o}'))['margin_cm'] for o in (0.,3.))
    assert middle==pytest.approx(5.6-1.75,abs=.2) and aside==pytest.approx(middle-3,abs=.2)
    assert analyze(recording(tmp_path,laps=.9,name='c'))['laps']==0


class Mock:
    """Records what would have been sent."""
    def __init__(self,root,laps=(),first=0): self.first=first;self.root=Path(root);self.sent=[];self.laps=list(laps);self.speed=(80.,15.)
    def processor(self): return self.speed
    def dashboard_open(self): return False
    def probe(self,plan,endpoint,stop_after_s=None): self.sent.append(('probe',plan.wheel,plan.throttle));return {'error':None}
    def raised_stop(self,byte,profile,saw):
        self.sent.append(('stop',byte));seen=saw();folder=self.root/'reports/floor_runs';folder.mkdir(parents=True,exist_ok=True)
        (folder/f'{byte}.json').write_text(json.dumps({'raised_stop_check':True,'operator_saw_stop':seen,'plan':{'throttle':byte},'finished_unix_s':time.time()}))
        return seen
    def race(self,profile):
        limit=load_verified_profile(profile)[1].throttle_forward;self.sent.append(('race',limit))
        return recording(self.root/'recordings',limit,name=f'20270101_0000{self.first+len(self.sent):02d}_00000001',**self.laps.pop(0))


@pytest.fixture
def car(tmp_path):
    (tmp_path/'local').mkdir();(tmp_path/'local/hardware-working-car.json').write_text(json.dumps(ORIGINAL))
    clock=[time.time()];said=[]
    def go(answers,laps=(),hardware=None,guide=Guide,first=0):
        replies=iter(answers);hardware=hardware or Mock(tmp_path,laps,first)
        def ask(_):
            answer=next(replies,'QUIT')
            if isinstance(answer,BaseException): raise answer
            return answer
        guide=guide(tmp_path,hardware,ask=ask,say=lambda text:said.append(str(text)),clock=lambda:clock[0],
                    sleep=lambda s:clock.__setitem__(0,clock[0]+s))
        guide.run();assert next(replies,None) is None,'Unused answers: '+said[-1]
        return hardware,guide
    go.root,go.clock,go.said=tmp_path,clock,said;return go


def steps(*bytes_,end='SAME'): return [SECURED,'NEUTRAL VERIFIED']+[v for b in bytes_[:-1] for v in (str(b),'FARTHER')]+[str(bytes_[-1]),end]


READY=[*BENCH,*steps(168,176,184,192,200),*steps(88,80,72),'','I CHECKED THIS']


def profile(car): return load_verified_profile(car.root/'local/hardware-working-car-v2.json')[1]


def test_from_the_bench_to_the_next_throttle_step(car):
    original=(car.root/'local/hardware-working-car.json').read_bytes()
    hardware,_=car([*READY,*RUN,'CLEAN LAP','RAISE 152','',RAISED_ACK,'ARM REAL CAR','STOPPED',*RUN,'LEFT LANE','LOWER 144',''],[{},{}])
    assert hardware.sent[:2]==[('probe',128,128),('probe',128,144)]
    assert all(s[2]==128 for s in hardware.sent if s[0]=='probe' and s[1]!=128)
    assert [s for s in hardware.sent if s[0]!='probe']==[('race',144),('stop',152),('race',152)]
    used=profile(car);assert (used.steering_left,used.steering_center,used.steering_right,used.throttle_forward)==(80,119,192,144)
    assert (car.root/'local/hardware-working-car.json').read_bytes()==original
    text='\n'.join(car.said);assert 'Lap times:' in text and 'Smallest margin' in text and text.isascii()


def test_a_right_limit_below_184_stops_before_any_lap(car):
    hardware,_=car([*BENCH,*steps(168,176,184),''])
    assert not any(s[0]=='race' for s in hardware.sent) and not (car.root/'local/hardware-working-car-v2.json').exists()
    assert any('right limit 176' in line for line in car.said)
    again,_=car(['',''])  # Still refused after a restart, without repeating the steps.
    assert again.sent==[]
    repeated,guide=car(['','REPEAT RIGHT',*steps(168,176,184,192)])
    assert guide.side('right')['verified_limit']==184


def test_it_resumes_after_an_interruption_without_repeating_measurements(car):
    car([*BENCH,*steps(168,176,184,192),SECURED,'NEUTRAL VERIFIED','88','FARTHER',''])  # The left side was not finished.
    hardware,guide=car(['',*steps(88,80,72),'','I CHECKED THIS',*RUN,'CLEAN LAP','RAISE 152','QUIT'],[{}])
    assert guide.state['raise_to']==152 and [s[1] for s in hardware.sent[:3]]==[88,80,72] and profile(car).throttle_forward==144
    hardware,_=car(['',RAISED_ACK,'ARM REAL CAR','STOPPED'])  # The STOP check comes next, not another lap.
    assert hardware.sent==[('stop',152)] and profile(car).throttle_forward==152


@pytest.mark.parametrize('answers',[['','yes'],['',SECURED,'no'],['',SECURED,'STILL','']])
def test_a_missing_confirmation_sends_nothing_more(car,answers):
    hardware,guide=car(answers)
    assert len(hardware.sent)==(0 if answers[-1]=='yes' else 1) and not guide.state.get('bench_ok')


def test_arming_words_are_needed_for_every_run_and_a_failed_stop_check_keeps_the_limit(car):
    hardware,_=car([*READY,'PREVIEW','arm']);assert not any(s[0]=='race' for s in hardware.sent)
    hardware,guide=car(['',*RUN,'CLEAN LAP','RAISE 152','',RAISED_ACK,'ARM REAL CAR','no'],[{}])
    assert profile(car).throttle_forward==144 and guide.state['raise_to'] is None


def test_the_cooling_break_survives_a_restart(car):
    car([*READY,*RUN,'LEFT LANE','QUIT'],[{}]);guide=car([])[1]
    begin=car.clock[0];guide.keep(cooling_until=begin+COOLING_S)
    car(['']) ;assert car.clock[0]-begin>=COOLING_S


def test_old_bench_checks_are_repeated(car):
    car([*BENCH]);car.clock[0]+=5*3600;hardware,_=car([*BENCH])
    assert hardware.sent==[('probe',128,128),('probe',128,144)]


def test_a_slow_laptop_stops_before_anything_is_sent(car):
    for speed in ((17.,20.),(90.,60.),(None,60.)):
        slow=Mock(car.root);slow.speed=speed;assert car([],hardware=slow)[0].sent==[]


@pytest.mark.parametrize('change,verdict',[({},'clean?'),({'error':'RuntimeError: Persistent loss of reliable track evidence'},'left'),
    ({'error':'TimeoutError: Camera frame exceeded'},'repeat'),({'laps':0},'repeat'),({'throttle_limit':140},'repeat'),({'distance_cm':0},'repeat')])
def test_advice(change,verdict):
    run=dict(error=None,distance_cm=300,throttle_limit=144,laps=1)
    assert advice(run|change,144)[0]==verdict


def test_two_failures_at_144_end_the_session_and_the_goal_ends_it_too(car):
    lost={'laps':.3,'error':'RuntimeError: Persistent loss of reliable track evidence'}
    hardware,_=car([*READY,*RUN,'',*RUN],[lost,lost]);assert any('Two failures' in l for l in car.said)
    car(['','',*RUN,'CLEAN LAP'],[{'laps':4.2,'speed':25.}]);assert any('TARGET REACHED' in l for l in car.said)


LOST={'laps':.1,'error':'RuntimeError: Persistent loss of reliable track evidence'}


def test_fast_laps_need_one_confirmation_and_survive_failures(car):
    car([*READY])
    hardware,guide=car(['START','','START','S','START','P','START','QUIT'],[LOST]*4,guide=FastGuide)
    assert hardware.sent==[('race',144)]*4 and profile(car).throttle_forward==144


def test_fast_break_is_two_minutes_after_a_short_run_and_five_after_a_long_one(car):
    car([*READY]);car.clock[0]+=COOLING_S
    begin=car.clock[0];car(['START','','QUIT'],[LOST],guide=FastGuide);assert car.clock[0]-begin==pytest.approx(120)
    begin=car.clock[0];car(['START','','START','Y','','QUIT'],[LOST|{'laps':.2},{}],guide=FastGuide,first=50)
    assert car.clock[0]-begin==pytest.approx(120+300)


def test_fast_steps_need_a_clean_lap_and_one_stop_check_per_new_value(car):
    car([*READY])
    hardware,_=car(['START','N','N','START','Y','N',RAISED_ACK,'ARM REAL CAR','STOPPED','START','P','START','Y','N','START','QUIT'],
                   [{},{},LOST,{},LOST],guide=FastGuide)
    assert hardware.sent==[('race',144),('race',144),('stop',152),('race',152),('race',144),('race',152)]


def test_at_152_a_clean_lap_opens_a_faster_target_speed_and_never_more_throttle(car):
    from racecar.control.floor import SPEED_STEPS
    car([*READY]);step=lambda:tuple(json.loads((car.root/'local/hardware-working-car-v2.json').read_text())['target_speed_cms'])
    hardware,guide=car(['START','Y','N',RAISED_ACK,'ARM REAL CAR','STOPPED','START','N','START','Y','N','QUIT'],[{},LOST,{}],guide=FastGuide)
    assert step()==SPEED_STEPS[1] and guide.state['clean'].keys()=={'144','152@26'}
    answers=[v for _ in range(3) for v in ('START','Y','N')];hardware,_=car([*answers,'QUIT'],[{}]*3,guide=FastGuide,first=20)
    assert step()==SPEED_STEPS[-1] and hardware.sent==[('race',152)]*3  # No new STOP check: the throttle limit is the same.
    car(['START','P','QUIT'],[LOST],guide=FastGuide,first=40);assert step()==SPEED_STEPS[-2] and profile(car).throttle_forward==152


def test_a_failed_stop_check_keeps_the_limit_in_fast_laps(car):
    car([*READY]);hardware,guide=car(['START','Y','N',RAISED_ACK,'ARM REAL CAR','no'],[{}],guide=FastGuide)
    assert profile(car).throttle_forward==144 and guide.state['raise_to'] is None and hardware.sent[-1]==('stop',152)


def test_a_step_chosen_before_the_steps_changed_continues_with_the_confirmed_clean_lap(car):
    car([*READY]);car(['START','Y','N','QUIT'],[{}],guide=FastGuide);_,guide=car([],guide=FastGuide);guide.keep(raise_to=148)
    hardware,_=car([RAISED_ACK,'ARM REAL CAR','STOPPED','QUIT'],guide=FastGuide)  # No new run at 144.
    assert hardware.sent==[('stop',152)] and profile(car).throttle_forward==152


def test_laps_are_counted_when_the_measured_turning_is_too_small(tmp_path):
    # Run 20261229_180320: the picture showed .62 of the real turning; two laps were counted as one.
    session=recording(tmp_path,laps=2.4);file=session/'diagnostics.jsonl';rows=[json.loads(v) for v in file.read_text().splitlines()]
    lap=180+2*math.pi*25;way=0.
    for row in rows:
        motion=row['evidence']['motion'];at=way%lap;way+=motion['forward_cm']
        motion['yaw_rad']*=.62;motion['yaw_rad']-=motion['forward_cm']*.004*(120<at<160)
    file.write_text('\n'.join(map(json.dumps,rows)));run=analyze(session)
    assert run['laps']==2 and run['lap_times_s']==pytest.approx([lap/14]*2,abs=.5)


def test_fast_laps_refuse_without_the_earlier_checks(car):
    assert car([],guide=FastGuide)[0].sent==[]
    car([*READY]);car.clock[0]+=25*3600;assert car([],guide=FastGuide)[0].sent==[]
    car.clock[0]-=25*3600;assert car(['no','QUIT'],guide=FastGuide)[0].sent==[]  # Only START starts.


def test_the_real_dashboard_ends_after_one_run_without_a_car(tmp_path,monkeypatch):
    """Local video and a journal instead of the camera and the car."""
    import socket,threading,urllib.request
    from racecar.hardware.process import ActuatorProcess
    from test_camera_run import road_video
    with socket.socket() as s: s.bind(('127.0.0.1',0));port=s.getsockname()[1]
    path=tmp_path/'v2.json';path.write_text(json.dumps(ORIGINAL));journal=tmp_path/'j'
    monkeypatch.setattr(race_session,'CAMERA',str(road_video(tmp_path/'in.mp4',count=16)))
    monkeypatch.setattr('racecar.hardware.process.ActuatorProcess',lambda **_:ActuatorProcess(journal=journal))
    def browser(url):
        assert url.endswith('/?race=1');body=dict(mode='physical-race',arm_ack='ARM REAL CAR',duration=4,countdown=0,record=True,max_throttle=1.)
        request=urllib.request.Request(url.split('/?')[0]+'/api/start',json.dumps(body).encode(),{'Content-Type':'application/json'})
        threading.Thread(target=lambda:urllib.request.urlopen(request).read(),daemon=True).start()
    monkeypatch.setattr('webbrowser.open',browser);hardware=Hardware(tmp_path);hardware.PORT=port
    session=hardware.race(path)
    assert session.is_dir() and analyze(session)['throttle_limit']==144 and not hardware.dashboard_open()
    assert json.loads(journal.read_text().splitlines()[-1])['throttle']==0
