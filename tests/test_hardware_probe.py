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
