"""Recording segments with nonblocking stop and explicit asynchronous failures."""
from concurrent.futures import ThreadPoolExecutor

from .encoded import EncodedRecorder,PacketTap
from .session import SessionRecorder
from .aligned import AlignedFrameRecorder,FrameTap


class RecordingCoordinator:
    def __init__(self,root,source=None,*,timeline=None,frame_transform=None):
        self.root,self.source=root,source
        self.session=self.encoded=None
        self.tap=None
        self.timeline=timeline;self.aligned=None;self.frame_tap=None
        self.frame_transform=frame_transform
        self.finalizers=ThreadPoolExecutor(max_workers=1,thread_name_prefix='recording-finalizer')
        self.pending=[]
        self.last_session_id=None

    @property
    def active(self): return self.session is not None

    def start(self,metadata=None):
        if self.active: return self.session.session_id
        self.check()
        copy_encoded=self.source is not None and self.source.info['codec'] in {'h264','hevc'}
        self.session=SessionRecorder(self.root,metadata=metadata,decoded_original=not copy_encoded)
        self.last_session_id=self.session.session_id
        if copy_encoded:
            try:
                self.encoded=EncodedRecorder(self.session.directory/'original.mp4',self.source.stream)
                self.tap=PacketTap(self.encoded)
                self.source.packet_sink=self.tap
            except Exception:
                self.session.close();self.session=None
                raise
        if self.timeline is not None:
            self.aligned=AlignedFrameRecorder(self.session,self.encoded,self.timeline,image_transform=self.frame_transform)
            self.frame_tap=FrameTap(self.aligned)
            self.source.frame_sink=self.frame_tap
        self.session.mark_sync('recording-requested')
        return self.last_session_id

    def mark_sync(self,label='countdown-zero'):
        return self.session.mark_sync(label) if self.session else None

    def submit(self,frame):
        self.check()
        if not self.session: return False
        if self.encoded and (not self.encoded.started or frame.pts_s<self.encoded.start_source_pts_s):
            # A mid-stream recording must start at an independently decodable GOP.
            # Earlier frames are outside this segment, not silently lost inside it.
            return False
        self.session.submit(frame)
        return True

    def snapshot(self):
        return {'recording':self.active,'session_id':self.last_session_id,
                'recording_waiting_keyframe':bool(self.encoded and not self.encoded.started),
                'recording_queue':self.session.queue.qsize() if self.session else 0,
                'recording_finalizing':sum(not f.done() for f in self.pending)}

    @staticmethod
    def _finalize(session,encoded,aligned=None):
        errors=[]
        for writer in (aligned,encoded,session):
            if writer is None: continue
            try: writer.close()
            except Exception as exc: errors.append(str(exc))
        if errors: raise RuntimeError('; '.join(errors))

    def stop(self):
        if not self.session: return
        if self.source is not None: self.source.packet_sink=None
        if self.tap: self.tap.detach();self.tap=None
        if self.source is not None: self.source.frame_sink=None
        if self.frame_tap: self.frame_tap.detach();self.frame_tap=None
        session,encoded=self.session,self.encoded
        aligned=self.aligned;self.aligned=None
        self.session=self.encoded=None
        self.pending.append(self.finalizers.submit(self._finalize,session,encoded,aligned))

    def check(self):
        for future in self.pending:
            if future.done(): future.result()
        for writer in (self.session,self.encoded,self.aligned):
            if writer and writer.error: raise RuntimeError(writer.error)

    def close(self):
        self.stop()
        try:
            for future in self.pending: future.result(timeout=45)
        finally:
            self.finalizers.shutdown(wait=False)
