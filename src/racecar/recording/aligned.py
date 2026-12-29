"""Record every decoded source frame even when control intentionally skips frames."""
from collections import deque
from dataclasses import fields,replace
from queue import Queue,Empty,Full
import threading
import time

from ..models import DriveCommand
from ..control.predictive import ControlPlan
from ..perception.vision import RoadObservation
from ..perception.overlay import annotate
from .session import RecordingFrame,RecordingBackpressure


class DecisionTimeline:
    def __init__(self):
        self.condition=threading.Condition();self.decisions=deque(maxlen=64);self.closed=False
        self.stopped_ns=None

    def publish(self,observation,plan,pts_s,phase):
        with self.condition:
            if self.closed: return
            self.decisions.append((observation,plan,pts_s,phase))
            self.condition.notify_all()

    def for_frame(self,frame):
        with self.condition:
            self.condition.wait_for(lambda:self.closed or self.decisions and
                self.decisions[-1][0].frame_id>=frame.stamp.frame_id,timeout=.06)
            if self.stopped_ns is not None and frame.stamp.received_ns>=self.stopped_ns:
                obs=RoadObservation(frame.stamp.frame_id,'unknown',0,'unknown',reason='shutdown-neutral')
                plan=ControlPlan(DriveCommand.neutral(frame.stamp.received_ns),None,0,'shutdown')
                return obs,plan,frame.stamp.pts_s,'shutdown'
            for decision in reversed(self.decisions):
                if decision[0].frame_id<=frame.stamp.frame_id: return decision
        return None

    def close(self):
        with self.condition:
            self.stopped_ns=time.monotonic_ns();self.closed=True;self.condition.notify_all()


class FrameTap:
    def __init__(self,writer): self.writer=writer;self.lock=threading.Lock()
    def __call__(self,frame):
        with self.lock:
            if self.writer: self.writer.submit(frame)
    def detach(self):
        with self.lock: self.writer=None


class AlignedFrameRecorder:
    def __init__(self,session,encoded,timeline,*,queue_size=32,image_transform=None):
        self.session,self.encoded,self.timeline=session,encoded,timeline
        self.image_transform=image_transform or (lambda image:image)
        self.queue=Queue(maxsize=queue_size);self.stop=threading.Event();self.error=None
        self.has_timed_frame=False
        self.thread=threading.Thread(target=self._write,name='native-frame-annotations',daemon=True)
        self.thread.start()

    def submit(self,frame):
        if self.error: raise RuntimeError(self.error)
        if frame.stamp.pts_s is None:
            if not self.has_timed_frame:
                metadata=self.session.metadata
                metadata['untimed_startup_frames_excluded']=metadata.get('untimed_startup_frames_excluded',0)+1
                return  # No source time exists for this explicitly reported startup prefix.
            raise ValueError('A frame inside the recording segment has no source timestamp')
        if self.encoded and (not self.encoded.started or frame.stamp.pts_s<self.encoded.start_source_pts_s): return
        self.has_timed_frame=True
        try: self.queue.put_nowait(frame)
        except Full:
            self.error=self.session.error='Native annotation queue full; original-FPS recording cannot continue'
            raise RecordingBackpressure(self.error) from None

    def _write(self):
        first_pts=None
        try:
            while not self.stop.is_set() or not self.queue.empty():
                try: frame=self.queue.get(timeout=.05)
                except Empty: continue
                try:
                    stamp=frame.stamp
                    if first_pts is None: first_pts=stamp.pts_s
                    decision=self.timeline.for_frame(frame)
                    if decision is None:
                        obs=RoadObservation(stamp.frame_id,'unknown',0,'unknown',reason='awaiting-control-evidence')
                        plan=ControlPlan(DriveCommand.neutral(stamp.received_ns),None,0,'preroll')
                        evidence_frame=None;age=None;phase='preroll'
                    else:
                        obs,plan,evidence_pts,phase=decision
                        evidence_frame=obs.frame_id;age=stamp.pts_s-evidence_pts
                        if obs.frame_id!=stamp.frame_id:
                            obs=replace(obs,frame_id=stamp.frame_id,state='predicted',confidence=min(.45,obs.confidence),
                                        reason=f'held-evidence-from-frame-{evidence_frame}',semantic=None)
                            # The held decision is normally made just after this frame
                            # arrived. It was really sent, so only its end counts.
                            if stamp.received_ns>=plan.command.expires_ns:
                                plan=ControlPlan(DriveCommand.neutral(stamp.received_ns),None,0,'expired-held-command')
                    overlay=annotate(self.image_transform(frame.image),obs,plan,time_s=stamp.pts_s-first_pts,frame_id=stamp.frame_id)
                    diagnostic={field.name:getattr(obs,field.name) for field in fields(obs) if field.name!='semantic'}
                    diagnostic.update(evidence_source_frame=evidence_frame,evidence_age_s=age,phase=phase,
                        received_ns=stamp.received_ns,decision_created_ns=plan.command.created_ns,
                        command_semantics='decision for this frame, or explicitly held prior valid request',
                        target_speed_mps=plan.target_speed_mps,model_speed_mps=plan.model_speed_mps,
                        stopping_distance_m=plan.stopping_distance_m)
                    self.session.submit(RecordingFrame(stamp.frame_id,stamp.pts_s,frame.image,overlay,
                        50+50*plan.command.steering,100*plan.command.throttle,diagnostic,frame.duration_s))
                finally: self.queue.task_done()
        except Exception as exc:
            self.error=f'{type(exc).__name__}: {exc}'
            self.session.error=self.session.error or self.error

    def close(self):
        self.stop.set();self.thread.join(15)
        if self.thread.is_alive(): raise TimeoutError('Native annotation writer did not finalize')
        if self.error: raise RuntimeError(self.error)
