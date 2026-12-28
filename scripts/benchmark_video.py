"""Sequential local-file evaluation. Acceptance coverage is not labeled accuracy."""
from collections import Counter
from datetime import datetime
from pathlib import Path
import argparse
import json
import hashlib
import sys
import time

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
import cv2
import numpy as np
from racecar.acquisition.video import VideoReader
from racecar.perception.vision import RoadPerception


def evaluate(path,output):
    model=RoadPerception()
    states=Counter();latencies=[];first_accepted=None;frames=0
    started=time.perf_counter()
    with VideoReader(str(path)) as source:
        info=dict(source.info)
        for frame in source:
            obs=model.process(frame.image,frame.stamp.frame_id,frame.stamp.pts_s)
            states[obs.state]+=1;latencies.append(obs.processing_ms);frames+=1
            if obs.state=='measured' and first_accepted is None:
                first_accepted=frame.stamp.frame_id
                cv2.imwrite(str(output/(path.stem+'_first_accepted.jpg')),frame.image)
                cv2.imwrite(str(output/(path.stem+'_first_semantic.png')),obs.semantic)
    category='external' if path.stem.startswith('demo') else 'no-track' if path.stem=='20260629103348' else 'on-track'
    return {'source':str(path.relative_to(root)),'category':category,'info':info,'frames':frames,
            'vision_sha256':hashlib.sha256((root/'src/racecar/perception/vision.py').read_bytes()).hexdigest(),
            'states':dict(states),'first_measured_frame':first_accepted,
            'processing_p50_ms':float(np.percentile(latencies,50)),
            'processing_p95_ms':float(np.percentile(latencies,95)),
            'wall_time_s':time.perf_counter()-started,
            'note':'Unlabeled sequential coverage; no path-accuracy or driving claim.'}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',action='append',type=Path)
    args=parser.parse_args()
    sources=args.source or sorted((root/'reference'/'fpv_set_3').glob('*.mp4'))+[root/'reference'/'fpv_set_7'/f'{i}.mp4' for i in range(4,9)]+[root/'reference'/'starter'/'my-car-control-master'/'video'/'20260629103348.mp4']
    output=root/'reports'/'sequential'/datetime.now().strftime('%Y%m%d_%H%M%S')
    output.mkdir(parents=True,exist_ok=False)
    results=[]
    for path in sources:
        result=evaluate(path.resolve(),output)
        results.append(result)
        (output/'results.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
        print(json.dumps(result),flush=True)
