import time
from fastapi.testclient import TestClient
from racecar.web.app import create_app


def test_dashboard_readiness_and_physical_motion_lock(tmp_path):
    with TestClient(create_app(tmp_path)) as client:
        assert client.get('/').status_code==200
        assert 'Your local pit wall' in client.get('/').text
        assert client.get('/api/status').json()['safety_state']=='disarmed'
        assert client.post('/api/start',json={'mode':'physical-race'}).status_code==403
        assert client.get('/api/frame/original').status_code==204
        assert client.get('/api/history').json()==[]


def test_simulation_end_to_end_and_recording_history(tmp_path):
    with TestClient(create_app(tmp_path)) as client:
        result=client.post('/api/start',json={'mode':'simulation','duration':.3,'countdown':0,'record':True})
        assert result.status_code==200
        deadline=time.monotonic()+20
        while time.monotonic()<deadline:
            status=client.get('/api/status').json()
            if status['stage'] in {'finished','fault'}: break
            time.sleep(.05)
        assert status['stage']=='finished',status
        assert status['frames']>=3
        assert client.get('/api/frame/overlay').status_code==200
        history=client.get('/api/history').json()
        assert history[0]['written_frames']==status['frames']
        assert history[0]['error'] is None


def test_invalid_source_and_early_operator_stop(tmp_path):
    with TestClient(create_app(tmp_path)) as client:
        assert client.post('/api/start',json={'mode':'replay','source':'../../missing.mp4'}).status_code==409
        assert client.post('/api/start',json={'mode':'simulation','countdown':3,'record':False}).status_code==200
        client.post('/api/stop')
        deadline=time.monotonic()+5
        while time.monotonic()<deadline and client.get('/api/status').json()['stage']=='stopping': time.sleep(.05)
        assert client.get('/api/status').json()['stage']=='finished'


def test_recording_can_start_and_stop_without_stopping_simulation(tmp_path):
    with TestClient(create_app(tmp_path)) as client:
        assert client.post('/api/recording',json={'enabled':True}).status_code==409
        client.post('/api/start',json={'mode':'simulation','duration':10,'countdown':0,'record':False})
        deadline=time.monotonic()+8
        while time.monotonic()<deadline:
            status=client.get('/api/status').json()
            if status.get('frames',0)>=2: break
            time.sleep(.05)
        assert client.post('/api/recording',json={'enabled':True}).status_code==200
        while time.monotonic()<deadline:
            status=client.get('/api/status').json()
            if status.get('recording') and status.get('frames',0)>=6: break
            time.sleep(.05)
        assert status['recording']
        first_count=status['frames']
        client.post('/api/recording',json={'enabled':False})
        while time.monotonic()<deadline:
            status=client.get('/api/status').json()
            if not status.get('recording') and status['frames']>first_count+2: break
            time.sleep(.05)
        assert status['stage']=='running' and not status['recording']
        assert status['frames']>first_count
        client.post('/api/stop')


def test_slow_preview_client_gets_latest_frame_instead_of_a_backlog(tmp_path):
    app=create_app(tmp_path)
    runtime=app.state.runtime
    try:
        iterator=runtime.stream('original')
        with runtime.frame_condition:
            runtime.images['original']=b'first';runtime.image_sequence=1
        assert b'first' in next(iterator)
        for index in range(2,10):
            with runtime.frame_condition:
                runtime.images['original']=str(index).encode();runtime.image_sequence=index
                runtime.frame_condition.notify_all()
        assert b'\r\n\r\n9\r\n' in next(iterator)
        iterator.close()
    finally: runtime.shutdown()


def test_lan_access_code_and_cross_origin_control_protection(tmp_path):
    with TestClient(create_app(tmp_path,access_code='local-test-access-code')) as client:
        assert 'Access code' in client.get('/').text
        assert client.get('/api/sources').status_code==401
        assert client.get('/api/frame/original').status_code==401
        assert client.post('/api/login',json={'code':'wrong'}).status_code==401
        assert client.post('/api/login',json={'code':'local-test-access-code'}).status_code==200
        assert client.get('/api/status').status_code==200
        assert 'Your local pit wall' in client.get('/').text
        assert client.post('/api/start',json={'mode':'simulation'},headers={'Origin':'https://unrelated.example'}).status_code==403


def test_network_preview_needs_explicit_network_capability_before_open(tmp_path,monkeypatch):
    calls=[]
    monkeypatch.setattr('racecar.acquisition.video.av.open',lambda *a,**k:calls.append(a))
    with TestClient(create_app(tmp_path,camera_source='rtsp://172.16.11.1/live/ch00_1')) as client:
        assert client.post('/api/start',json={'mode':'camera-preview'}).status_code==403
        assert client.post('/api/start',json={'mode':'physical-race','arm_ack':'ARM REAL CAR'}).status_code==403
    assert calls==[]


def test_stop_while_idle_does_not_leave_start_permanently_busy(tmp_path):
    with TestClient(create_app(tmp_path)) as client:
        stopped=client.post('/api/stop').json()
        assert stopped['stage']=='finished' and stopped['safety_state']=='stopped'
        assert client.post('/api/start',json={'mode':'simulation','duration':.1,'countdown':0,'record':False}).status_code==200
        client.post('/api/stop')


def test_physical_pipeline_fault_latches_with_local_video_and_journal_only(tmp_path,monkeypatch):
    import json
    from dataclasses import asdict
    from test_camera_run import road_video
    from racecar.hardware.process import ActuatorProcess
    from racecar.hardware.transport import ActuatorCalibration,REQUIRED_VERIFICATIONS
    source=road_video(tmp_path/'input.mp4',count=16)
    profile={name:True for name in REQUIRED_VERIFICATIONS}
    profile.update(control_mode='image',calibration_verified=False,verification_evidence={'synthetic_test':True},
        actuator_calibration=asdict(ActuatorCalibration(96,128,160,128,144)),control_endpoint={'host':'172.16.11.1','port':23458})
    profile['steering_response']={'straight_byte':118,'curvature_per_byte':.0009}  # As in a v2 profile.
    path=tmp_path/'hardware.json';path.write_text(json.dumps(profile))
    journal=tmp_path/'actuator.jsonl'
    monkeypatch.setattr('racecar.hardware.process.ActuatorProcess',lambda **_:ActuatorProcess(journal=journal))
    app=create_app(tmp_path,camera_source=str(source),physical_profile=path,allow_motors=True,operator_present=True)
    with TestClient(app) as client:
        assert client.post('/api/start',json={'mode':'physical-race','arm_ack':'ARM REAL CAR','duration':4,'countdown':0,'record':False}).status_code==200
        deadline=time.monotonic()+8
        while time.monotonic()<deadline:
            status=client.get('/api/status').json()
            if status['stage']=='fault': break
            time.sleep(.03)
        assert status['fault_latched'] is True,status
        assert client.post('/api/start',json={'mode':'physical-race','arm_ack':'ARM REAL CAR'}).status_code==403
        assert client.post('/api/clear-fault',json={'confirmed':False}).status_code==403
        assert client.post('/api/clear-fault',json={'confirmed':True}).status_code==200
        rows=[json.loads(line) for line in journal.read_text().splitlines()]
        assert any(row['throttle']>0 for row in rows) and rows[-1]['throttle']==0


def test_integrated_live_preview_with_untimed_first_frame_and_delayed_decode(tmp_path,monkeypatch):
    import racecar.runtime as runtime_module
    from test_camera_run import LiveCameraFixture
    calls=[]
    def fixture_reader(source,**options):
        calls.append((source,options))
        return LiveCameraFixture(initial_delay=.35)
    monkeypatch.setattr(runtime_module,'VideoReader',fixture_reader)
    with TestClient(create_app(tmp_path,camera_source='rtsp://192.0.2.1/live',allow_network=True)) as client:
        response=client.post('/api/start',json={'mode':'camera-preview','duration':1.2,'countdown':0,'record':False})
        assert response.status_code==200
        deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            state=client.get('/api/status').json()
            if state['stage'] in {'finished','fault'}: break
            time.sleep(.025)
        assert state['stage']=='finished',state
        assert state['source_missing_pts']==1 and state['frames']>=10
        assert state['speed']==0 and not state['motion_enabled']
        assert client.get('/api/frame/overlay').status_code==200
        assert client.get('/api/history').json()==[]
    assert calls==[('rtsp://192.0.2.1/live',{'allow_network':True,'open_timeout':10.,'read_timeout':5.})]


def test_camera_only_preview_uses_explicit_roi_without_motor_permission(tmp_path,monkeypatch):
    import json
    import racecar.runtime as runtime_module
    from test_camera_run import LiveCameraFixture
    profile=tmp_path/'profile.json'
    profile.write_text(json.dumps({'perception_horizon':.62}))
    monkeypatch.setattr(runtime_module,'VideoReader',lambda *a,**k:LiveCameraFixture())
    with TestClient(create_app(tmp_path,camera_source='rtsp://192.0.2.1/live',allow_network=True,
                               physical_profile=profile)) as client:
        assert client.post('/api/start',json={'mode':'camera-preview','duration':.7,'countdown':0,'record':False}).status_code==200
        deadline=time.monotonic()+5
        while time.monotonic()<deadline:
            state=client.get('/api/status').json()
            if state['stage'] in {'finished','fault'}: break
            time.sleep(.025)
        assert state['stage']=='finished',state
        assert state['perception_horizon']==.62 and state['perception_width']==640
        assert not state['motion_enabled'] and state['speed']==0
