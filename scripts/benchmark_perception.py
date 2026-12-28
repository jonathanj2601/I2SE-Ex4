"""Private sampled-frame diagnostics. Coverage is NOT labeled accuracy."""
from dataclasses import asdict
import json
from pathlib import Path
import sys

root=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(root/'src'))
import cv2
import numpy as np
from racecar.perception.vision import RoadPerception


if __name__=='__main__':
    output=root/'reports'/'perception_baseline'
    output.mkdir(parents=True,exist_ok=True)
    summaries=[]
    for directory in sorted((root/'reference'/'analysis'/'frames').iterdir()):
        model=RoadPerception(acquisition_frames=1)  # Isolated bootstrap evidence only.
        frames=sorted(directory.glob('*.jpg'))
        results=[]; tiles=[]
        for i,path in enumerate(frames):
            image=cv2.imread(str(path))
            # Sparse samples are independent: no temporal credit across multi-second gaps.
            model.reset()
            result=model.process(image,frame_id=i,timestamp_s=float(i))
            row={k:v for k,v in asdict(result).items() if k!='semantic'}
            row['source_sample']=path.name
            results.append(row)
            if i in (0,len(frames)//2,len(frames)-1):
                raw=cv2.resize(image,(640,360))
                semantic=cv2.resize(result.semantic,(640,360))
                label=f'{directory.name} {i}: {result.state} score={result.confidence:.2f}'
                cv2.putText(raw,label,(8,24),cv2.FONT_HERSHEY_SIMPLEX,.5,(0,220,255),1)
                tiles.append(np.hstack((raw,semantic)))
        cv2.imwrite(str(output/(directory.name+'.jpg')),np.vstack(tiles))
        external=directory.name.startswith('demo')
        negative=directory.name=='20260629103348'
        summary={'source':directory.name,'category':'external' if external else 'no-track' if negative else 'on-track',
                 'sample_count':len(results),'measured':sum(r['state']=='measured' for r in results),
                 'unknown':sum(r['state']=='unknown' for r in results),
                 'processing_p95_ms':float(np.percentile([r['processing_ms'] for r in results],95)),
                 'note':'Unlabeled sampled-frame coverage, not accuracy or driving performance.',
                 'frames':results}
        summaries.append(summary)
        print(json.dumps({k:v for k,v in summary.items() if k!='frames'}),flush=True)
    (output/'sampled_results.json').write_text(json.dumps(summaries,indent=2),encoding='utf-8')
