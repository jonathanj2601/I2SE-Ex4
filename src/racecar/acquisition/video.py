"""Timestamp-preserving PyAV video input with explicit network opt-in."""
from dataclasses import dataclass
from pathlib import Path
import time
from urllib.parse import urlsplit, urlunsplit

import av
import numpy as np

from ..models import FrameStamp


def validate_source(source: str, allow_network: bool = False) -> tuple[str, bool]:
    """Validate before av.open can create any connection, including RTSP setup."""
    if not source or "\x00" in source:
        raise ValueError("A local video path or explicit RTSP URL is required")
    if "://" in source:
        parsed = urlsplit(source)
        if parsed.scheme.lower() not in {"rtsp", "rtsps"} or not parsed.hostname:
            raise ValueError("Only local files and RTSP/RTSPS sources are supported")
        _ = parsed.port  # Reject malformed ports before any process or connection.
        if not allow_network:
            raise PermissionError("Network video requires explicit --allow-network")
        return source, True
    path = Path(source).expanduser().resolve()
    if not path.is_file():
        raise FileNotFoundError(path)
    return str(path), False


def source_label(source: str) -> str:
    if "://" not in source:
        return str(Path(source))
    parsed = urlsplit(source)
    host = parsed.hostname or "unknown"
    if parsed.port:
        host += f":{parsed.port}"
    return urlunsplit((parsed.scheme, host, parsed.path, "", ""))


@dataclass(slots=True)
class DecodedFrame:
    image: np.ndarray
    stamp: FrameStamp
    decode_wait_ms: float
    conversion_ms: float
    duration_s: float | None = None


class VideoReader:
    """One demux/decode session. Nothing opens until context entry."""

    def __init__(self, source: str, *, allow_network: bool = False,
                 open_timeout: float = 5.0, read_timeout: float = 2.0,
                 transport: str = "tcp", packet_sink=None):
        self.source, self.is_network = validate_source(source, allow_network)
        if open_timeout <= 0 or read_timeout <= 0:
            raise ValueError("Timeouts must be positive")
        if transport not in {"tcp", "udp"}:
            raise ValueError("RTSP transport must be tcp or udp")
        self.open_timeout, self.read_timeout = open_timeout, read_timeout
        self.transport = transport
        self.container = None
        self.stream = None
        self.info: dict = {}
        self.packet_sink = packet_sink
        self.frame_sink = None
        self.stop_requested = None

    def __enter__(self):
        options = {"rtsp_transport": self.transport} if self.is_network else {}
        self.container = av.open(self.source, options=options,
                                 timeout=(self.open_timeout, self.read_timeout))
        try:
            self.stream = self.container.streams.video[0]
            # Avoid implicit frame-thread queues; decoding still honors codec references.
            self.stream.codec_context.thread_count = 1
            self.info = {
                "source": source_label(self.source), "network": self.is_network,
                "codec": self.stream.codec_context.name,
                "width": self.stream.codec_context.width,
                "height": self.stream.codec_context.height,
                "nominal_fps": float(self.stream.average_rate) if self.stream.average_rate else None,
                "time_base": str(self.stream.time_base),
                "duration_s": float(self.stream.duration * self.stream.time_base)
                if self.stream.duration is not None else None,
                "metadata_rotation": self.stream.metadata.get("rotate"),
            }
            return self
        except BaseException:
            self.container.close()
            self.container = None
            raise

    def __iter__(self):
        if self.container is None:
            raise RuntimeError("Use VideoReader as a context manager")
        def decode_packets():
            stopped=False
            for packet in self.container.demux(self.stream):
                if self.stop_requested is not None and self.stop_requested.is_set():
                    stopped=True;break
                sink=self.packet_sink
                if sink is not None and packet.size:
                    sink(packet)
                yield from packet.decode()
                if self.stop_requested is not None and self.stop_requested.is_set():
                    stopped=True;break
            if stopped:
                try: yield from self.stream.codec_context.decode(None)
                except av.error.EOFError: pass
        decoder = iter(decode_packets())
        frame_id = 0
        while True:
            started = time.monotonic_ns()
            try:
                frame = next(decoder)
            except StopIteration:
                return
            received = time.monotonic_ns()
            image = frame.to_ndarray(format="bgr24")
            converted = time.monotonic_ns()
            pts = float(frame.pts * frame.time_base) if frame.pts is not None else None
            yield DecodedFrame(image, FrameStamp(frame_id, pts, received),
                               (received - started) / 1e6, (converted - received) / 1e6,
                               float(frame.duration*frame.time_base) if frame.duration else None)
            frame_id += 1

    def __exit__(self, *_):
        if self.container is not None:
            self.container.close()
            self.container = None
