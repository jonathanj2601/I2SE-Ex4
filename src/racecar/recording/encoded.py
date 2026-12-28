"""Bounded asynchronous packet remux from the existing ingest connection."""
from pathlib import Path
from queue import Queue, Empty, Full
import json
import threading

import av

from .session import RecordingBackpressure


class PacketTap:
    """Detach a live callback atomically before asynchronously closing its writer."""
    def __init__(self,writer):
        self.writer=writer;self.lock=threading.Lock()

    def __call__(self,packet):
        with self.lock:
            if self.writer is not None: self.writer.submit(packet)

    def detach(self):
        with self.lock: self.writer=None


class EncodedRecorder:
    """Copy H.264/HEVC packets; never decode/re-encode or open another source.

    Attach submit as VideoReader.packet_sink before iteration. Close this writer
    before closing the input stream that supplied its codec template.
    """

    def __init__(self, path, template, *, queue_size=128):
        if queue_size < 1:
            raise ValueError('Queue capacity must be positive')
        if template.codec_context.name not in {'h264', 'hevc'}:
            raise ValueError('Encoded source recording requires H.264 or HEVC')
        self.path=Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        if self.path.exists():
            raise FileExistsError(self.path)
        self.queue=Queue(maxsize=queue_size)
        self.stop_event=threading.Event()
        self.closed=False
        self.error=None
        self.accepted=self.written=self.skipped_until_keyframe=0
        self.skipped_untimed_startup=0
        self.started=False
        self.derived_dts_packets=0
        self.start_source_pts_s=None
        self.first_pts=self.last_pts=None
        self.time_base=str(template.time_base)
        self.template=template
        self.container=self.stream=None
        self.thread=threading.Thread(target=self._write,name='encoded-recording',daemon=True)
        self.thread.start()

    def submit(self, packet):
        if self.closed or self.error:
            raise RuntimeError(f'Encoded recording unavailable: {self.error or "closed"}')
        if not packet.size:
            return
        if packet.pts is None:
            if not self.started:
                self.skipped_untimed_startup+=1
                return  # Wait for a timed keyframe; never synthesize source PTS.
            raise ValueError('Encoded video packet is missing presentation timing inside the recording segment')
        dts=packet.dts
        if dts is None:
            if self.template.codec_context.name=='h264' and not self.template.codec_context.has_b_frames:
                dts=packet.pts;self.derived_dts_packets+=1
            else: raise ValueError('Decode timing is missing for a possibly reordered stream')
        if not self.started:
            if not packet.is_keyframe:
                self.skipped_until_keyframe+=1
                return
            self.started=True
            self.start_source_pts_s=float(packet.pts*packet.time_base)
        clone=av.Packet(bytes(packet))
        clone.pts,clone.dts,clone.duration=packet.pts,dts,packet.duration
        clone.time_base=packet.time_base
        clone.is_keyframe=packet.is_keyframe
        try:
            self.queue.put_nowait(clone)
        except Full:
            raise RecordingBackpressure('Encoded recorder queue full; packets cannot be silently dropped') from None
        self.accepted+=1

    def _write_packet(self,packet):
        pts_s=float(packet.pts*packet.time_base)
        packet.stream=self.stream
        self.container.mux(packet)
        if self.first_pts is None:
            self.first_pts=pts_s
        self.last_pts=pts_s
        self.written+=1

    def _write(self):
        try:
            self.container=av.open(str(self.path),'w',format='mp4',options={
                'movflags':'frag_keyframe+empty_moov+default_base_moof',
                'flush_packets':'1','avoid_negative_ts':'disabled'})
            self.stream=self.container.add_stream_from_template(self.template)
            self.stream.time_base=self.template.time_base
            while not self.stop_event.is_set() or not self.queue.empty():
                try: packet=self.queue.get(timeout=.05)
                except Empty: continue
                try: self._write_packet(packet)
                finally: self.queue.task_done()
        except Exception as exc:
            self.error=f'{type(exc).__name__}: {exc}'
        finally:
            try:
                if self.container: self.container.close()
            except Exception as exc: self.error=self.error or str(exc)
            output_first_pts=None
            if self.written:
                try:
                    with av.open(str(self.path)) as saved:
                        first=next(saved.decode(video=0))
                        output_first_pts=float(first.pts*first.time_base)
                except Exception as exc:
                    self.error=self.error or f'Final recording validation: {exc}'
            report={
                'accepted_packets':self.accepted,'written_packets':self.written,
                'skipped_before_keyframe':self.skipped_until_keyframe,
                'skipped_untimed_startup_packets':self.skipped_untimed_startup,
                'first_source_pts_s':self.first_pts,'last_source_pts_s':self.last_pts,
                'source_time_base':self.time_base,'error':self.error,
                'dts_derived_from_pts_without_b_frames':self.derived_dts_packets,
                'output_first_pts_s':output_first_pts,
                'presentation_offset_s':output_first_pts-self.first_pts
                    if output_first_pts is not None and self.first_pts is not None else None,
                'format':'Original encoded packets in fragmented MP4; no video re-encoding',
                'timing':'Source intervals preserved; fragmented MP4 may add a constant presentation offset, reported above'
            }
            try: self.path.with_suffix('.bitstream.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
            except Exception as exc: self.error=self.error or f'Manifest write failed: {exc}'

    def close(self,timeout=15):
        self.closed=True
        self.stop_event.set()
        self.thread.join(timeout)
        if self.thread.is_alive(): raise TimeoutError('Encoded recording did not finalize')
        if self.error: raise RuntimeError(self.error)

    def __enter__(self): return self
    def __exit__(self,*_): self.close()
