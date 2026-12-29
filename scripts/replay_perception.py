"""Offline before/after replay of the perception on recorded video. No hardware.

Usage: replay_perception.py VIDEO [VIDEO ...] [--src DIR] [--max-frames N] [--json FILE]
--src selects another checkout's `src`, e.g. an archived baseline, for comparison.
"""
import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import json
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]


def replay(task):
    video,src,max_frames=task
    sys.path.insert(0,str(src))
    import av
    import numpy as np
    from racecar.perception.vision import RoadPerception
    model=RoadPerception()
    states,reasons,latency,confidence=Counter(),Counter(),[],[]
    run=longest=drops=0;acquired=False;last='unknown'
    with av.open(str(video)) as source:
        stream=source.streams.video[0]
        for index,frame in enumerate(source.decode(stream)):
            if index>=max_frames: break
            if frame.pts is None: continue
            seen=model.process(frame.to_ndarray(format='bgr24'),index,float(frame.pts*frame.time_base))
            states[seen.state]+=1;latency.append(seen.processing_ms)
            if seen.state=='measured':
                confidence.append(seen.confidence);acquired=True;run=0
            else:
                reasons[seen.reason]+=1
                if acquired:
                    run+=1;longest=max(longest,run);drops+=last=='measured'
            last=seen.state
    total=max(1,sum(states.values()))
    return {'video':str(video),'frames':total,'states':dict(states),
            'measured_pct':round(100*states['measured']/total,1),
            'drops_after_acquisition':drops,'longest_drop_frames':longest,
            'reasons':dict(reasons.most_common(5)),
            'confidence_median':round(float(np.median(confidence)),3) if confidence else None,
            'ms_p50_p95':[round(float(v),1) for v in np.percentile(latency or [0],[50,95])]}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('videos',nargs='+',type=Path)
    parser.add_argument('--src',type=Path,default=ROOT/'src')
    parser.add_argument('--max-frames',type=int,default=400)
    parser.add_argument('--workers',type=int,default=4)
    parser.add_argument('--json',type=Path)
    args=parser.parse_args()
    missing=[str(v) for v in args.videos if not v.is_file()]
    if missing: parser.error('Local files only; not found: '+', '.join(missing))
    with ProcessPoolExecutor(args.workers) as pool:
        results=list(pool.map(replay,[(v,args.src,args.max_frames) for v in args.videos]))
    for r in results:
        name=Path(r['video']);label=name.parent.name if name.stem=='original' else name.stem
        print(f"{label[:26]:26s} n={r['frames']:4d} measured={r['measured_pct']:5.1f}% drops={r['drops_after_acquisition']:2d} "
              f"longest={r['longest_drop_frames']:3d} conf={r['confidence_median']} ms={r['ms_p50_p95']} {r['states']} {r['reasons']}")
    if args.json: args.json.write_text(json.dumps(results,indent=2),encoding='utf-8')
