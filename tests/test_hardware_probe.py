import json

import pytest

from racecar.hardware.probe import ProbePlan,run_probe
from racecar.hardware.protocol import build_packet


def test_probe_limits_and_authorization_precede_any_connection(tmp_path):
    for arguments in ({'throttle':145},{'wheel':63},{'duration_s':1.},{'watchdog_gap_s':2.}):
        with pytest.raises(ValueError): ProbePlan(**arguments)
    with pytest.raises(PermissionError):
        run_probe(ProbePlan(),tmp_path/'report.json',endpoint=('172.16.11.1',23458))


def test_bounded_probe_and_watchdog_gap_use_journal_only(tmp_path):
    log=tmp_path/'journal.jsonl'
    result=run_probe(ProbePlan(throttle=132,duration_s=.15,watchdog_gap_s=.5),
                     tmp_path/'report.json',journal=log)
    entries=[json.loads(line) for line in log.read_text().splitlines()]
    assert result['error'] is None and result['physical_stop_verified'] is False
    assert entries[-1]['packet']==build_packet().hex()
    pulse=[entry for entry in entries if bytes.fromhex(entry['packet'])[10]==132]
    last_pulse=max(e['time_ns'] for e in pulse)
    next_neutral=min(e['time_ns'] for e in entries if e['time_ns']>last_pulse and e['packet']==build_packet().hex())
    assert (next_neutral-last_pulse)/1e9>=.48


def test_automatic_stop_uses_existing_event_inside_bounded_pulse(tmp_path):
    log=tmp_path/'stop.jsonl'
    result=run_probe(ProbePlan(throttle=136,duration_s=.4),tmp_path/'stop.json',
                     journal=log,stop_after_s=.2)
    events={event['phase']:event['time_ns'] for event in result['events']}
    assert .15<(events['operator-stop-request']-events['bounded-pulse'])/1e9<.35
    assert (events['best-effort-neutral']-events['bounded-pulse'])/1e9<.4
    rows=[json.loads(line) for line in log.read_text().splitlines()]
    assert rows[-1]['packet']==build_packet().hex()
    assert result['physical_stop_verified'] is False


def test_link_loss_fixture_disconnects_automatically_without_network(monkeypatch,tmp_path):
    import threading
    import racecar.hardware.probe as probe
    sent=[];disconnects=[]
    class FakeTransport:
        def __init__(self,*args,**kwargs): pass
        def send(self,packet): sent.append(packet)
        def close(self): pass
    monkeypatch.setattr(probe,'UdpTransport',FakeTransport)
    monkeypatch.setattr(probe,'_disconnect_wifi',lambda:disconnects.append(True))
    report=tmp_path/'link.json'
    probe._probe_worker(ProbePlan(throttle=136,duration_s=.4,watchdog_gap_s=.5),
                        ('192.0.2.1',23458),None,str(report),threading.Event(),disconnect_wifi=True)
    result=json.loads(report.read_text())
    assert disconnects==[True]
    assert result['wifi_disconnect']['completed_before_fallback'] is True
    assert build_packet(128,136) in sent and sent[-1]==build_packet()
    assert result['physical_stop_verified'] is False


def test_bad_stop_timing_and_wifi_journal_rejected_before_any_execution(tmp_path):
    for delay in (0,.4,1):
        with pytest.raises(ValueError):
            run_probe(ProbePlan(duration_s=.4),tmp_path/'unused',journal=tmp_path/'journal',stop_after_s=delay)
    with pytest.raises(ValueError):
        run_probe(ProbePlan(),tmp_path/'unused',journal=tmp_path/'journal',disconnect_wifi=True)
    assert not list(tmp_path.iterdir())
