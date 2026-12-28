"""Continuously drain one source; consumers get the newest decoded frame only."""
import threading
import time
from collections import deque


class LatestFrames:
    def __init__(self,reader,*,pace_local=True):
        self.reader=reader
        self.pace_local=pace_local
        self.condition=threading.Condition()
        self.stop_event=threading.Event();self.ready=threading.Event()
        self.reader.stop_requested=self.stop_event
        self.resume_event=threading.Event()
        self.latest=None;self.done=False;self.error=None
        self.phase='opening'
        self.decoded_frames=0
        self.cadence_ratio=None;self.timing_stable=False
        self.arrivals=deque(maxlen=8)
        self.thread=threading.Thread(target=self._capture,name='camera-ingest',daemon=True)

    def start(self,*,paused=False):
        if not paused: self.resume_event.set()
        self.thread.start()
        if not self.ready.wait(self.reader.open_timeout+1):
            self.stop_event.set();raise TimeoutError('Camera source did not open in time')
        if self.error: raise RuntimeError(self.error)
        return self

    def resume(self): self.resume_event.set()

    def _capture(self):
        try:
            with self.reader:
                self.phase='decoding'
                self.ready.set()
                self.resume_event.wait()
                if self.stop_event.is_set(): return
                first_pts=None;started=time.monotonic()
                for frame in self.reader:
                    if self.pace_local and not self.reader.is_network and frame.stamp.pts_s is not None:
                        if first_pts is None: first_pts=frame.stamp.pts_s
                        delay=frame.stamp.pts_s-first_pts-(time.monotonic()-started)
                        self.stop_event.wait(max(0,delay))
                        # Local replay pacing is simulated arrival, not file-read time.
                        from ..models import FrameStamp
                        frame.stamp=FrameStamp(frame.stamp.frame_id,frame.stamp.pts_s,time.monotonic_ns())
                    with self.condition:
                        self.arrivals.append((frame.stamp.pts_s,frame.stamp.received_ns/1e9))
                        self.timing_stable=False
                        self.cadence_ratio=None
                        if (len(self.arrivals)==8 and all(p[0] is not None for p in self.arrivals)
                                and all(b[0]>a[0] for a,b in zip(self.arrivals,list(self.arrivals)[1:]))):
                            source_span=self.arrivals[-1][0]-self.arrivals[0][0]
                            receive_span=self.arrivals[-1][1]-self.arrivals[0][1]
                            self.cadence_ratio=receive_span/source_span if source_span>0 else None
                            self.timing_stable=self.cadence_ratio is not None and .75<=self.cadence_ratio<=1.3
                        self.latest=frame;self.decoded_frames+=1
                        self.condition.notify_all()
                    frame_sink=self.reader.frame_sink
                    if frame_sink is not None: frame_sink(frame)
        except Exception as exc:
            self.error=f'{type(exc).__name__} during camera {self.phase}: {exc}'
        finally:
            with self.condition:
                self.done=True;self.ready.set();self.condition.notify_all()

    def get(self,after_id=-1,timeout=.2):
        with self.condition:
            fresh=self.condition.wait_for(lambda:self.done or self.stop_event.is_set() or
                    self.latest is not None and self.latest.stamp.frame_id>after_id,timeout)
            if self.latest is not None and self.latest.stamp.frame_id>after_id:
                return self.latest
            if self.error: raise ConnectionError(self.error)
            if self.done or self.stop_event.is_set(): raise EOFError('Camera source ended')
            if not fresh: raise TimeoutError('No fresh camera frame before the deadline')
            raise EOFError('Camera source stopped')

    def close(self):
        self.stop_event.set()
        self.resume_event.set()
        with self.condition: self.condition.notify_all()
        if self.thread.ident is None: return
        self.thread.join(self.reader.read_timeout+self.reader.open_timeout+1)
        if self.thread.is_alive():
            raise TimeoutError('Native capture did not stop; restart the application before reconnecting')
