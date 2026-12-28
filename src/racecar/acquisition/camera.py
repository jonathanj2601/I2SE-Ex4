"""Standalone, camera-only diagnostics. No motor sender exists in this module."""
import argparse
from collections import deque
import csv
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import multiprocessing as mp
from pathlib import Path
from queue import Empty, Full
import threading
import time
import uuid

from .video import VideoReader, source_label, validate_source


@dataclass(frozen=True)
class CameraConfig:
    source: str
    allow_network: bool = False
    duration_s: float = 60.0
    max_frames: int | None = None
    rotation: int = 0
    open_timeout_s: float = 5.0
    read_timeout_s: float = 2.0
    transport: str = "tcp"

    def validate(self):
        validate_source(self.source, self.allow_network)
        if self.duration_s <= 0 or self.rotation not in {0, 90, 180, 270}:
            raise ValueError("Positive duration and rotation 0/90/180/270 required")
        if self.max_frames is not None and self.max_frames < 1:
            raise ValueError("Frame limit must be positive")
        if self.open_timeout_s <= 0 or self.read_timeout_s <= 0:
            raise ValueError("Timeouts must be positive")


def _latest(queue, value):
    try:
        queue.put_nowait(value)
    except Full:
        try:
            queue.get_nowait()
        except Empty:
            pass
        try:
            queue.put_nowait(value)
        except Full:
            pass


def _capture(config: CameraConfig, frame_queue, events, stop, directory: str):
    import cv2
    import numpy as np

    output = Path(directory)
    started = time.monotonic()
    arrivals = deque(maxlen=120)
    waits, conversion, intervals = [], [], []
    count = 0
    previous_pts = None
    repeated_or_backwards = 0
    result = {"status": "opening", "frames": 0, "interruptions": 0,
              "physical_motion_available": False, "rotation_applied_degrees": config.rotation}
    try:
        with (output / "frame_diagnostics.csv").open("w", newline="", encoding="utf-8") as log:
            writer = csv.writer(log)
            writer.writerow(["frame", "source_pts_s", "receive_monotonic_ns", "decode_wait_ms",
                             "conversion_ms", "native_width", "native_height"])
            with VideoReader(config.source, allow_network=config.allow_network,
                             open_timeout=config.open_timeout_s,
                             read_timeout=config.read_timeout_s, transport=config.transport) as reader:
                result.update(reader.info)
                result["status"] = "connected"
                events.put({"kind": "connected", "data": dict(result)})
                for decoded in reader:
                    if stop.is_set():
                        result["status"] = "stopped"
                        break
                    now = time.monotonic()
                    arrivals.append(now)
                    count += 1
                    pts = decoded.stamp.pts_s
                    if pts is not None and previous_pts is not None:
                        if pts <= previous_pts:
                            repeated_or_backwards += 1
                        else:
                            intervals.append(pts - previous_pts)
                    previous_pts = pts
                    waits.append(decoded.decode_wait_ms)
                    conversion.append(decoded.conversion_ms)
                    image = decoded.image
                    height, width = image.shape[:2]
                    writer.writerow([decoded.stamp.frame_id, pts, decoded.stamp.received_ns,
                                     decoded.decode_wait_ms, decoded.conversion_ms, width, height])
                    if config.rotation:
                        image = cv2.rotate(image, {90: cv2.ROTATE_90_CLOCKWISE,
                                                   180: cv2.ROTATE_180,
                                                   270: cv2.ROTATE_90_COUNTERCLOCKWISE}[config.rotation])
                    if count == 1:
                        cv2.imwrite(str(output / "first_frame.png"), image)
                    preview = image
                    if image.shape[1] > 960:
                        scale = 960 / image.shape[1]
                        preview = cv2.resize(image, (960, round(image.shape[0] * scale)))
                    okay, jpeg = cv2.imencode(".jpg", preview, [cv2.IMWRITE_JPEG_QUALITY, 78])
                    if not okay:
                        raise RuntimeError("Preview JPEG encoding failed")
                    arrival_fps = (len(arrivals) - 1) / (arrivals[-1] - arrivals[0]) if len(arrivals) > 1 and arrivals[-1] > arrivals[0] else 0
                    snapshot = {**result, "status": "receiving", "frames": count,
                                "last_frame": decoded.stamp.frame_id, "last_pts_s": pts,
                                "last_receive_ns": decoded.stamp.received_ns,
                                "arrival_fps": arrival_fps,
                                "decode_wait_ms": decoded.decode_wait_ms,
                                "conversion_ms": decoded.conversion_ms}
                    _latest(frame_queue, (jpeg.tobytes(), snapshot))
                    if count % 20 == 0:
                        log.flush()
                    if (config.max_frames and count >= config.max_frames) or now - started >= config.duration_s:
                        result["status"] = "complete"
                        break
                else:
                    result["status"] = "stream-ended" if reader.is_network else "end-of-file"
                    if reader.is_network:
                        result["interruptions"] += 1
    except Exception as exc:
        result.update(status="error", interruptions=1,
                      error_type=type(exc).__name__,
                      error=str(exc).replace(config.source, source_label(config.source)))
    finally:
        result.update(frames=count, elapsed_s=time.monotonic() - started,
                      pts_nonincreasing=repeated_or_backwards,
                      source_timing_fps=1 / float(np.mean(intervals)) if intervals else None,
                      decode_wait_p95_ms=float(np.percentile(waits, 95)) if waits else None,
                      conversion_p95_ms=float(np.percentile(conversion, 95)) if conversion else None,
                      latency_note="Local decode/wait and conversion only; not sensor-to-screen latency.")
        events.put({"kind": "finished", "data": result})
        frame_queue.cancel_join_thread()


PAGE = b'''<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Camera diagnostic</title><style>body{background:#111827;color:#e5e7eb;font:16px system-ui;margin:24px;max-width:1100px}img{width:100%;border-radius:12px;background:#000}pre{white-space:pre-wrap}b{color:#5eead4}</style>
<h1>Camera-only diagnostic</h1><p><b>No motor-control sender. Motion unavailable.</b></p>
<img id="camera" alt="Waiting for a decoded camera frame"><pre id="status">Waiting...</pre>
<script>setInterval(async()=>{try{let r=await fetch('/status');let s=await r.json();document.querySelector('#status').textContent=JSON.stringify(s,null,2);if(s.frames)document.querySelector('#camera').src='/frame.jpg?t='+Date.now()}catch(e){}},250)</script></html>'''


class PreviewServer:
    def __init__(self, host="127.0.0.1", port=8765):
        self.lock = threading.Lock()
        self.jpeg = None
        self.status = {"status": "opening", "frames": 0, "physical_motion_available": False}
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = self.path.split("?", 1)[0]
                with owner.lock:
                    status, jpeg = dict(owner.status), owner.jpeg
                if path == "/":
                    payload, kind, code = PAGE, "text/html; charset=utf-8", 200
                elif path == "/status":
                    status["frame_age_ms"] = (time.monotonic_ns() - status["last_receive_ns"]) / 1e6 if "last_receive_ns" in status else None
                    payload, kind, code = json.dumps(status).encode(), "application/json", 200
                elif path == "/frame.jpg" and jpeg:
                    payload, kind, code = jpeg, "image/jpeg", 200
                else:
                    payload, kind, code = b"Not available", "text/plain", 404
                try:
                    self.send_response(code)
                    self.send_header("Content-Type", kind)
                    self.send_header("Content-Length", str(len(payload)))
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    self.wfile.write(payload)
                except (ConnectionError, OSError):
                    pass

            def log_message(self, *_):
                pass

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.daemon_threads = True
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)

    def start(self):
        self.thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=2)


def run_diagnostic(config: CameraConfig, output: Path, *, serve: bool = True,
                   host="127.0.0.1", port=8765) -> dict:
    config.validate()  # No child process or listener before source authorization.
    output.mkdir(parents=True, exist_ok=False)
    session_id = output.name
    context = mp.get_context("spawn")
    frames, events, stop = context.Queue(maxsize=2), context.Queue(), context.Event()
    process = context.Process(target=_capture, args=(config, frames, events, stop, str(output)), daemon=True)
    preview = PreviewServer(host, port) if serve else None
    result = {"status": "opening", "frames": 0, "physical_motion_available": False}
    if preview:
        preview.start()
        print(f"Preview: http://{host}:{preview.server.server_port}", flush=True)
    started = last_activity = time.monotonic()
    try:
        process.start()
        finished = False
        while not finished:
            try:
                jpeg, snapshot = frames.get(timeout=.05)
                last_activity = time.monotonic()
                result = snapshot
                if preview:
                    with preview.lock:
                        preview.jpeg, preview.status = jpeg, snapshot
            except Empty:
                pass
            while True:
                try:
                    event = events.get_nowait()
                except Empty:
                    break
                result = event["data"]
                last_activity = time.monotonic()
                print(json.dumps({"event": event["kind"], **result}), flush=True)
                if event["kind"] == "finished":
                    finished = True
                if preview:
                    with preview.lock:
                        preview.status = dict(result)
            now = time.monotonic()
            if now - started > config.duration_s + config.open_timeout_s:
                result.update(status="duration-limit")
                break
            if now - last_activity > config.open_timeout_s + config.read_timeout_s + 3:
                result.update(status="stalled", interruptions=1)
                break
            if not process.is_alive() and not finished:
                # A completed process may have its final event in transit.
                try:
                    event = events.get(timeout=.5)
                    result = event["data"]
                except Empty:
                    result.update(status="worker-exited", exit_code=process.exitcode)
                break
    except KeyboardInterrupt:
        result.update(status="user-stopped")
    finally:
        stop.set()
        if process.pid:
            process.join(timeout=config.read_timeout_s + 1)
            if process.is_alive():
                process.terminate()
                process.join(timeout=2)
                result["worker_terminated_after_timeout"] = True
        if preview:
            preview.close()
        report = {"session_id": session_id, "created_utc": datetime.now(timezone.utc).isoformat(),
                  "configuration": {**asdict(config), "source": source_label(config.source)},
                  **result, "orientation_note": "Check the preview visually; rotation is user-selected, not automatically calibrated."}
        (output / "camera_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
        frames.close()
        events.close()
    print(f"Diagnostic report: {output / 'camera_report.json'}", flush=True)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description="Read-only camera/video diagnostics; no vehicle commands")
    parser.add_argument("--source", required=True, help="Local MP4 or user-authorized RTSP URL")
    parser.add_argument("--allow-network", action="store_true")
    parser.add_argument("--duration", type=float, default=60)
    parser.add_argument("--frames", type=int)
    parser.add_argument("--rotation", type=int, choices=[0, 90, 180, 270], default=0)
    parser.add_argument("--transport", choices=["tcp", "udp"], default="tcp")
    parser.add_argument("--no-serve", action="store_true")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args(argv)
    config = CameraConfig(args.source, args.allow_network, args.duration, args.frames,
                          args.rotation, transport=args.transport)
    root = Path(__file__).resolve().parents[3]
    output = args.output or root / "reports" / ("camera_" + datetime.now().strftime("%Y%m%d_%H%M%S_") + uuid.uuid4().hex[:8])
    try:
        report = run_diagnostic(config, output, serve=not args.no_serve, host=args.host, port=args.port)
    except (ValueError, PermissionError, FileNotFoundError, OSError) as exc:
        parser.exit(2, f"Cannot start diagnostic: {exc}\n")
    return 0 if report.get("frames", 0) > 0 and report["status"] not in {"error", "stalled", "worker-exited"} else 1
