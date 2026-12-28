"""Decode real local reference samples and original synthetic HEVC, never a URL."""
from pathlib import Path
import json
import sys
import time

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root / "src"))
sys.path.insert(0, str(root / "tests"))
import av
from media_factory import make_video
from racecar.acquisition.video import VideoReader

if __name__ == "__main__":
    output = root / "reports" / "environment"
    output.mkdir(parents=True, exist_ok=True)
    hevc = make_video(output / "synthetic_hevc.mkv", codec="libx265", count=20)
    sources = [hevc]
    reference = root / "reference"
    sources.extend(sorted(reference.glob("fpv_set_*/*.mp4")))
    sources.extend(sorted(reference.glob("starter/**/video/*.mp4")))
    result = []
    for source in sources:
        started = time.perf_counter()
        count, pts = 0, []
        with VideoReader(str(source)) as reader:
            info = dict(reader.info)
            for frame in reader:
                count += 1
                pts.append(frame.stamp.pts_s)
        elapsed = time.perf_counter() - started
        result.append({**info, "decoded_frames": count, "decode_elapsed_s": elapsed,
                       "decode_fps": count / elapsed, "first_pts_s": pts[0] if pts else None,
                       "last_pts_s": pts[-1] if pts else None})
        print(source.name, info["codec"], count, round(count/elapsed, 1), "decode FPS", flush=True)
    report = {"python": sys.version, "executable": sys.executable,
              "pyav_version": av.__version__, "ffmpeg_libraries": av.library_versions,
              "note": "Local decode benchmark, not live-stream latency or physical verification.",
              "sources": result}
    (output / "codec_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
