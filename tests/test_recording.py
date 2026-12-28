import csv
import json
import time

import av
import numpy as np
import pytest

from racecar.recording.session import SessionRecorder,RecordingFrame,RecordingBackpressure
from racecar.recording.verify import verify_session


def decoded(path):
    with av.open(str(path)) as video:
        return [(frame.to_ndarray(format='bgr24'),float(frame.pts*frame.time_base)) for frame in video.decode(video=0)]


def test_lossless_source_variable_timing_and_minimal_csv(tmp_path):
    originals=[]
    times=[2.,2.05,2.09,2.20,2.25]
    with SessionRecorder(tmp_path) as recorder:
        recorder.mark_sync()
        for i,pts in enumerate(times):
            image=np.random.default_rng(i).integers(0,255,(96,160,3),dtype=np.uint8)
            originals.append(image)
            recorder.submit(RecordingFrame(i,pts,image,255-image,50,.2,{'state':'measured'}))
    source=decoded(recorder.directory/'original.nut')
    overlay=decoded(recorder.directory/'overlay.mp4')
    assert len(source)==len(overlay)==5
    for expected,(image,_) in zip(originals,source): np.testing.assert_array_equal(image,expected)
    assert [p for _,p in source]==pytest.approx([p-times[0] for p in times],abs=1e-6)
    assert [p for _,p in overlay]==pytest.approx([p-times[0] for p in times],abs=1e-6)
    with (recorder.directory/'telemetry.csv').open() as f: rows=list(csv.reader(f))
    assert rows[0]==['time','frame','wheel','speed'] and len(rows)==6
    assert [float(row[0]) for row in rows[1:]]==pytest.approx([p-times[0] for p in times])
    report=json.loads((recorder.directory/'session.json').read_text())
    assert report['written_frames']==5 and report['error'] is None
    assert len(report['synchronization_events'])==1
    assert verify_session(recorder.directory)['valid']


def test_recording_finalizes_after_source_failure(tmp_path):
    recorder=None
    with pytest.raises(ConnectionError):
        with SessionRecorder(tmp_path) as recorder:
            image=np.zeros((96,160,3),np.uint8)
            recorder.submit(RecordingFrame(0,0,image,image,50,0,{}))
            raise ConnectionError('injected camera disconnect')
    assert len(decoded(recorder.directory/'original.nut'))==1
    assert json.loads((recorder.directory/'session.json').read_text())['written_frames']==1


def test_empty_recording_and_invalid_sequence(tmp_path):
    with SessionRecorder(tmp_path) as recorder:
        image=np.zeros((96,160,3),np.uint8)
        recorder.submit(RecordingFrame(0,0,image,image,50,0,{}))
        with pytest.raises(ValueError): recorder.submit(RecordingFrame(0,.05,image,image,50,0,{}))
    with SessionRecorder(tmp_path) as empty: pass
    assert json.loads((empty.directory/'session.json').read_text())['written_frames']==0


def test_native_25fps_frame_durations_are_preserved(tmp_path):
    with SessionRecorder(tmp_path) as recorder:
        image=np.zeros((96,160,3),np.uint8)
        for i in range(5):
            recorder.submit(RecordingFrame(i,i*.04,image,image,50,0,{},duration_s=.04))
    for name in ('original.nut','overlay.mp4'):
        with av.open(str(recorder.directory/name)) as video:
            frames=list(video.decode(video=0))
        assert [float(f.duration*f.time_base) for f in frames]==pytest.approx([.04]*5,abs=1e-6)


def test_resolution_change_is_explicitly_rejected(tmp_path):
    with SessionRecorder(tmp_path) as recorder:
        image=np.zeros((96,160,3),np.uint8)
        recorder.submit(RecordingFrame(0,0,image,image,50,0,{}))
        changed=np.zeros((120,160,3),np.uint8)
        with pytest.raises(ValueError,match='resolution changed'):
            recorder.submit(RecordingFrame(1,.05,changed,changed,50,0,{}))


def test_manifest_disk_failure_is_reported_to_caller(tmp_path,monkeypatch):
    from pathlib import Path
    original=Path.write_text
    def fail_manifest(path,*args,**kwargs):
        if path.name=='session.json': raise OSError('injected disk-full error')
        return original(path,*args,**kwargs)
    monkeypatch.setattr(Path,'write_text',fail_manifest)
    recorder=SessionRecorder(tmp_path)
    with pytest.raises(RuntimeError,match='Manifest write failed'): recorder.close()
