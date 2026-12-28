"""Lossless decoded-source master, timed overlay and minimal required CSV.

The original master is pixel-lossless decoded camera video, not a bitstream remux.
The exact supplied source PTS is retained in the separate diagnostic log.
"""
from dataclasses import dataclass
from datetime import datetime,timezone
from fractions import Fraction
import csv
import json
import math
from pathlib import Path
from queue import Queue,Empty,Full
import threading
import time
import uuid

import av


class RecordingBackpressure(RuntimeError): pass


@dataclass
class RecordingFrame:
    frame_id: int
    pts_s: float
    original: object
    overlay: object
    wheel: float
    speed: float
    diagnostics: dict
    duration_s: float | None = None


class SessionRecorder:
    def __init__(self, root: Path, *, queue_size=32, metadata=None, decoded_original=True):
        if queue_size<1: raise ValueError("Queue capacity must be positive")
        self.session_id=datetime.now().strftime("%Y%m%d_%H%M%S_")+uuid.uuid4().hex[:8]
        self.directory=Path(root)/self.session_id
        self.directory.mkdir(parents=True,exist_ok=False)
        self.queue=Queue(maxsize=queue_size)
        self.stop_event=threading.Event()
        self.error=None
        self.accepted=self.written=0
        self.last_frame_id=-1
        self.last_pts=None
        self.native_shape=None
        self.duration_estimated_frames=0
        self.metadata=metadata or {}
        self.decoded_original=decoded_original
        self.events=[]
        self.closed=False
        self.thread=threading.Thread(target=self._write,name="recording-writer",daemon=True)
        self.thread.start()

    def mark_sync(self,label="countdown-zero"):
        event={"event":label,"monotonic_ns":time.monotonic_ns(),"utc":datetime.now(timezone.utc).isoformat()}
        self.events.append(event)
        return event

    def submit(self,frame: RecordingFrame):
        if self.closed or self.error:
            raise RuntimeError(f"Recording unavailable: {self.error or 'closed'}")
        if not all(math.isfinite(v) for v in (frame.pts_s,frame.wheel,frame.speed)):
            raise ValueError('Recording timestamps and controls must be finite')
        if frame.duration_s is not None and (not math.isfinite(frame.duration_s) or frame.duration_s<=0):
            raise ValueError('Frame duration must be positive or explicitly unknown')
        if frame.frame_id<=self.last_frame_id or self.last_pts is not None and frame.pts_s<=self.last_pts:
            raise ValueError("Frames and timestamps must increase strictly")
        if frame.original.shape!=frame.overlay.shape:
            raise ValueError("Source and overlay must preserve identical resolution")
        if self.native_shape is not None and frame.original.shape!=self.native_shape:
            raise ValueError('Native resolution changed; start a new calibrated segment')
        copy=RecordingFrame(frame.frame_id,frame.pts_s,
                            frame.original.copy() if self.decoded_original else frame.original,
                            frame.overlay.copy(),
                            frame.wheel,frame.speed,dict(frame.diagnostics),frame.duration_s)
        try:
            self.queue.put_nowait(copy)
        except Full:
            raise RecordingBackpressure("Recorder queue full; control must not wait") from None
        self.accepted+=1
        self.native_shape=frame.original.shape
        self.last_frame_id,self.last_pts=frame.frame_id,frame.pts_s

    def _write(self):
        original=overlay=None
        source_stream=overlay_stream=None
        first_pts=None
        previous_pts=None
        time_base=Fraction(1,1_000_000)
        try:
            with (self.directory/'telemetry.csv').open('w',newline='',encoding='utf-8') as csv_file, \
                 (self.directory/'diagnostics.jsonl').open('w',encoding='utf-8') as diagnostics:
                writer=csv.writer(csv_file)
                writer.writerow(['time','frame','wheel','speed'])
                while not self.stop_event.is_set() or not self.queue.empty():
                    try: item=self.queue.get(timeout=.05)
                    except Empty: continue
                    try:
                        if overlay is None:
                            h,w=item.original.shape[:2]
                            rate=Fraction(1/item.duration_s).limit_denominator(1_000_000) if item.duration_s else Fraction(20,1)
                            if self.decoded_original:
                                original=av.open(str(self.directory/'original.nut'),'w',format='nut')
                                source_stream=original.add_stream('ffv1',rate=rate)
                            overlay=av.open(str(self.directory/'overlay.mp4'),'w')
                            overlay_stream=overlay.add_stream('libx264',rate=rate)
                            for stream in (source_stream,overlay_stream):
                                if stream is None: continue
                                stream.cctx.width,stream.cctx.height=w,h
                                stream.cctx.time_base=time_base
                            if source_stream: source_stream.cctx.pix_fmt='bgr0'
                            overlay_stream.cctx.pix_fmt='yuv420p' if w%2==0 and h%2==0 else 'yuv444p'
                            overlay_stream.cctx.options={'preset':'ultrafast','crf':'21','bf':'0'}
                            first_pts=item.pts_s
                        relative=item.pts_s-first_pts
                        pts=round(relative/time_base)
                        duration=item.duration_s
                        if duration is None:
                            self.duration_estimated_frames+=1
                            duration=item.pts_s-previous_pts if previous_pts is not None else .05
                        for container,stream,image in [(original,source_stream,item.original),(overlay,overlay_stream,item.overlay)]:
                            if container is None: continue
                            frame=av.VideoFrame.from_ndarray(image,format='bgr24')
                            frame.pts,frame.time_base=pts,time_base
                            for packet in stream.encode(frame):
                                packet.duration=max(1,round(duration/packet.time_base))
                                container.mux(packet)
                        writer.writerow([f'{relative:.9f}',item.frame_id,f'{item.wheel:.6f}',f'{item.speed:.6f}'])
                        diagnostics.write(json.dumps({'frame':item.frame_id,'source_pts_s':item.pts_s,**item.diagnostics})+'\n')
                        self.written+=1
                        previous_pts=item.pts_s
                        if self.written%20==0:
                            csv_file.flush();diagnostics.flush()
                    finally:
                        self.queue.task_done()
                for container,stream in [(original,source_stream),(overlay,overlay_stream)]:
                    if container:
                        for packet in stream.encode(): container.mux(packet)
        except Exception as exc:
            self.error=f'{type(exc).__name__}: {exc}'
        finally:
            for container in (original,overlay):
                if container:
                    try: container.close()
                    except Exception as exc: self.error=self.error or str(exc)
            report={'session_id':self.session_id,'accepted_frames':self.accepted,'written_frames':self.written,
                    'error':self.error,'metadata':self.metadata,'synchronization_events':self.events,
                    'source_format':'FFV1 lossless decoded BGR frames in NUT; not encoded-packet remux'
                        if self.decoded_original else 'Encoded packet source in original.mp4; see original.bitstream.json',
                    'timing':'source intervals preserved at microsecond precision; normalized to first PTS',
                    'duration_estimated_frames':self.duration_estimated_frames,
                    'physical_results_verified':False}
            try: (self.directory/'session.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
            except Exception as exc: self.error=self.error or f'Manifest write failed: {exc}'

    def close(self,timeout=30):
        self.closed=True
        self.stop_event.set()
        self.thread.join(timeout)
        if self.thread.is_alive():
            raise TimeoutError("Recording writer did not finalize in time")
        if self.error: raise RuntimeError(self.error)

    def __enter__(self): return self
    def __exit__(self,*_): self.close()
