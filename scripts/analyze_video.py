"""Offline analysis and recording; accepts local video only and has no actuator."""
from dataclasses import asdict
from pathlib import Path
import argparse
import sys
import time

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
from racecar.acquisition.video import VideoReader
from racecar.control.predictive import PredictiveController
from racecar.perception.vision import RoadPerception
from racecar.perception.overlay import annotate
from racecar.recording.session import SessionRecorder,RecordingFrame,RecordingBackpressure
from racecar.recording.encoded import EncodedRecorder


if __name__=='__main__':
    parser=argparse.ArgumentParser(description='Analyze local FPV without contacting hardware')
    parser.add_argument('--source',required=True)
    parser.add_argument('--frames',type=int)
    parser.add_argument('--output',type=Path,default=root/'recordings')
    args=parser.parse_args()
    perception,controller=RoadPerception(),PredictiveController()
    with VideoReader(args.source) as source, SessionRecorder(args.output,metadata={'mode':'replay','source':source.info},decoded_original=False) as recorder, EncodedRecorder(recorder.directory/'original.mp4',source.stream) as encoded:
        source.packet_sink=encoded.submit
        print('Session:',recorder.session_id,flush=True)
        for decoded in source:
            pts=decoded.stamp.pts_s
            if pts is None: raise RuntimeError('Source PTS missing; cannot claim synchronized original timing')
            obs=perception.process(decoded.image,decoded.stamp.frame_id,pts)
            plan=controller.plan(obs,decoded.stamp.received_ns)
            image=annotate(decoded.image,obs,plan,time_s=pts,frame_id=decoded.stamp.frame_id)
            diagnostics={k:v for k,v in asdict(obs).items() if k!='semantic'}
            item=RecordingFrame(decoded.stamp.frame_id,pts,decoded.image,image,
                                50+50*plan.command.steering,100*plan.command.throttle,diagnostics,decoded.duration_s)
            # Offline analysis may pace acquisition; live control uses submit once
            # and treats backpressure as a visible recording fault instead.
            while True:
                try: recorder.submit(item);break
                except RecordingBackpressure: time.sleep(.01)
            if args.frames and decoded.stamp.frame_id+1>=args.frames: break
        print('Recording:',recorder.directory,flush=True)
