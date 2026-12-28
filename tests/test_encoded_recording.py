import hashlib
import json
import threading
import time

import av
import pytest

from media_factory import make_video
from racecar.acquisition.video import VideoReader
from racecar.recording.encoded import EncodedRecorder
from racecar.recording.session import RecordingBackpressure


def packets(path):
    with av.open(str(path)) as video:
        return [(hashlib.sha256(bytes(p)).hexdigest(),float(p.pts*p.time_base),float(p.dts*p.time_base))
                for p in video.demux(video=0) if p.size and p.pts is not None]


@pytest.mark.parametrize('codec',['libx264','libx265'])
def test_original_encoded_payload_timing_and_resolution(codec,tmp_path):
    path=make_video(tmp_path/'input.mp4',codec=codec,count=5,timestamps_ms=[0,40,90,150,220])
    output=tmp_path/'original.mp4'
    with VideoReader(str(path)) as source:
        with EncodedRecorder(output,source.stream) as recorder:
            source.packet_sink=recorder.submit
            frames=list(source)
    before,after=packets(path),packets(output)
    assert [p[0] for p in after]==[p[0] for p in before]
    offset=after[0][1]-before[0][1]
    assert [p[1] for p in after]==pytest.approx([p[1]+offset for p in before])
    assert [p[2] for p in after]==pytest.approx([p[2]+offset for p in before])
    with VideoReader(str(output)) as source:
        recorded=list(source)
        assert source.info['width']==160 and source.info['height']==96
    assert len(recorded)==len(frames)==5
    assert [f.stamp.pts_s for f in recorded]==pytest.approx([f.stamp.pts_s+offset for f in frames])
    report=json.loads(output.with_suffix('.bitstream.json').read_text())
    assert report['written_packets']==5 and report['error'] is None
    assert report['presentation_offset_s']==pytest.approx(offset)


def test_disconnect_finalizes_existing_packets(tmp_path):
    path=make_video(tmp_path/'input.mp4',count=12)
    output=tmp_path/'original.mp4'
    with pytest.raises(ConnectionError):
        with VideoReader(str(path)) as source:
            with EncodedRecorder(output,source.stream) as recorder:
                source.packet_sink=recorder.submit
                iterator=iter(source)
                for _ in range(4): next(iterator)
                raise ConnectionError('injected source disconnect')
    with VideoReader(str(output)) as source:
        assert len(list(source))>=4


def test_slow_disk_reports_backpressure_without_blocking_ingest(tmp_path):
    entered,release=threading.Event(),threading.Event()
    class SlowRecorder(EncodedRecorder):
        def _write_packet(self,packet):
            entered.set()
            release.wait(3)
            super()._write_packet(packet)
    path=make_video(tmp_path/'input.mp4',count=12)
    with av.open(str(path)) as source:
        recorder=SlowRecorder(tmp_path/'original.mp4',source.streams.video[0],queue_size=1)
        try:
            incoming=(p for p in source.demux(video=0) if p.size and p.pts is not None)
            recorder.submit(next(incoming))
            assert entered.wait(2)
            recorder.submit(next(incoming))
            started=time.perf_counter()
            with pytest.raises(RecordingBackpressure): recorder.submit(next(incoming))
            assert time.perf_counter()-started<.05
        finally:
            release.set()
            recorder.close()


def test_non_reordered_h264_can_derive_missing_dts_without_reencoding(tmp_path):
    path=make_video(tmp_path/'input.mp4',count=5)
    output=tmp_path/'original.mp4'
    with VideoReader(str(path)) as source:
        with EncodedRecorder(output,source.stream) as recorder:
            for packet in source.container.demux(source.stream):
                if not packet.size: continue
                packet.dts=None
                recorder.submit(packet)
    assert [p[0] for p in packets(output)]==[p[0] for p in packets(path)]
    report=json.loads(output.with_suffix('.bitstream.json').read_text())
    assert report['dts_derived_from_pts_without_b_frames']==5


def test_untimed_startup_packet_waits_for_timed_keyframe_but_midsegment_fails(tmp_path):
    path=make_video(tmp_path/'input.mp4',count=5)
    output=tmp_path/'original.mp4'
    with VideoReader(str(path)) as source:
        with EncodedRecorder(output,source.stream) as recorder:
            recorder.submit(av.Packet(b'untimed startup'))
            assert not recorder.started and recorder.skipped_untimed_startup==1
            for packet in source.container.demux(source.stream):
                if packet.size: recorder.submit(packet)
            with pytest.raises(ValueError,match='inside the recording segment'):
                recorder.submit(av.Packet(b'untimed midsegment'))
    assert len(packets(output))==5
    report=json.loads(output.with_suffix('.bitstream.json').read_text())
    assert report['skipped_untimed_startup_packets']==1
