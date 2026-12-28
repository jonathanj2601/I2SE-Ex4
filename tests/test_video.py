import av
import pytest

from media_factory import make_video
from racecar.acquisition.video import VideoReader, source_label, validate_source


def test_network_opt_in_happens_before_open(monkeypatch):
    called = []
    monkeypatch.setattr(av, "open", lambda *_a, **_k: called.append(True))
    with pytest.raises(PermissionError):
        VideoReader("rtsp://172.16.11.1/live/ch00_1")
    assert not called


def test_source_labels_do_not_expose_credentials():
    assert source_label("rtsp://name:password@192.0.2.1:8554/live?token=secret") == "rtsp://192.0.2.1:8554/live"
    with pytest.raises(ValueError):
        validate_source("https://example.invalid/video", allow_network=True)


@pytest.mark.parametrize("codec,expected", [("libx264", "h264"), ("libx265", "hevc")])
def test_actual_h264_and_hevc_decode(tmp_path, codec, expected):
    source = make_video(tmp_path / f"{expected}.mkv", codec=codec)
    with VideoReader(str(source)) as reader:
        assert reader.info["codec"] == expected
        frames = list(reader)
    assert len(frames) == 12
    assert frames[0].image.shape == (96, 160, 3)
    assert [f.stamp.frame_id for f in frames] == list(range(12))
    assert [f.stamp.pts_s for f in frames] == pytest.approx([i * .05 for i in range(12)], abs=.002)
    assert all(f.decode_wait_ms >= 0 and f.conversion_ms >= 0 for f in frames)


def test_variable_timing_is_not_replaced_by_nominal_fps(tmp_path):
    timestamps = [0, 50, 90, 200, 250, 410]
    source = make_video(tmp_path / "variable.mkv", count=6, timestamps_ms=timestamps)
    with VideoReader(str(source)) as reader:
        pts = [frame.stamp.pts_s for frame in reader]
    assert pts == pytest.approx([p / 1000 for p in timestamps], abs=.002)
