"""Original synthetic video fixtures; no supplied reference material is embedded."""
from fractions import Fraction
from pathlib import Path

import av
import numpy as np


def make_video(path: Path, codec="libx264", count=12, width=160, height=96,
               timestamps_ms=None):
    with av.open(str(path), "w") as container:
        stream = container.add_stream(codec, rate=20)
        stream.cctx.width, stream.cctx.height, stream.cctx.pix_fmt = width, height, "yuv420p"
        stream.codec_context.time_base = Fraction(1, 1000)
        stream.cctx.options = {"preset": "ultrafast"}
        if codec == "libx265":
            stream.cctx.options["x265-params"] = "log-level=error:pools=1:frame-threads=1"
        for i in range(count):
            image = np.zeros((height, width, 3), dtype=np.uint8)
            image[:, :width//2] = ((20 + i * 2)%256, 70, 180)
            image[:, width//2:] = (180, (50 + i * 2)%256, 25)
            frame = av.VideoFrame.from_ndarray(image, format="bgr24")
            frame.pts = timestamps_ms[i] if timestamps_ms is not None else 50 * i
            frame.time_base = Fraction(1, 1000)
            for packet in stream.encode(frame):
                container.mux(packet)
        for packet in stream.encode():
            container.mux(packet)
    return path
