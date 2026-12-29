"""Speed and turning radius of short runs from fixed-phone videos. Local files only.

Usage: measure_phone.py [VIDEO ...]      default: every video in reports/phone
Name each file by its bytes, e.g. w160_t144_a.mp4. For every video a check picture
is written with the found canvas corners, the path of the car and the fitted circle.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
import json
from pathlib import Path
import re
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src'))
FOLDER=ROOT/'reports/phone'
TYPES={'.mp4','.mov','.m4v','.avi','.mkv'}


def analyze(task):
    path,corners,size=task
    import cv2
    import numpy as np
    from racecar import phone
    path=Path(path);named=re.search(r'w(\d+)_t(\d+)',path.stem.lower())
    result={'video':path.name,'wheel':int(named[1]) if named else None,'throttle':int(named[2]) if named else None}
    check=path.parent/'results'/(path.stem+'_check.jpg');check.parent.mkdir(exist_ok=True)
    try:
        scene=phone.empty_scene(path);corners=phone.find_canvas(scene,size) if corners is None else phone.order_corners(corners,size)
        if corners is None:
            for x in range(0,scene.shape[1],100): cv2.putText(scene,str(x),(x,14),0,.45,(0,0,255),1);cv2.line(scene,(x,0),(x,scene.shape[0]),(0,0,255),1)
            for y in range(0,scene.shape[0],100): cv2.putText(scene,str(y),(2,y+14),0,.45,(0,0,255),1);cv2.line(scene,(0,y),(scene.shape[1],y),(0,0,255),1)
            cv2.imwrite(str(check),scene)
            raise ValueError(f'Canvas corners not found. Read them from {check.name} and pass --corners')
        track=phone.follow(path,corners,size,scene);spans=phone.runs(track)
        matrix,shape=phone.top_view(corners,size);top=cv2.warpPerspective(scene,matrix,shape)
        for a,b in spans: cv2.polylines(top,[np.int32(track.position[a:b+1]*phone.PX)],False,(0,0,255),2)
        if not spans: raise ValueError('The car did not move')
        # Handling the car also counts as motion: the run is the longest one.
        span=max(spans,key=lambda s:np.linalg.norm(np.diff(track.position[s[0]:s[1]+1],axis=0),axis=1).sum())
        result.update(phone.measure(track,span),other_motions=len(spans)-1)
        if result['radius_cm']:
            center,radius,_=phone.circle(track.position[span[0]:span[1]+1])
            cv2.circle(top,tuple(int(v) for v in center*phone.PX),int(radius*phone.PX),(255,120,0),1)
        cv2.imwrite(str(check),top)
    except (ValueError,OSError) as error: result['error']=str(error)
    return result


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('videos',nargs='*',type=Path)
    parser.add_argument('--corners',help='x1,y1,x2,y2,x3,y3,x4,y4 read from the check picture (any order)')
    parser.add_argument('--canvas',default='160x60',help='canvas size in cm')
    args=parser.parse_args()
    size=tuple(float(v) for v in args.canvas.lower().split('x'))
    corners=[float(v) for v in args.corners.split(',')] if args.corners else None
    if len(size)!=2 or min(size)<=0 or corners and len(corners)!=8: parser.error('Bad --canvas or --corners')
    videos=args.videos or sorted(p for p in FOLDER.glob('*') if p.suffix.lower() in TYPES)
    if not videos: parser.error(f'No videos in {FOLDER}')
    if missing:=[str(v) for v in videos if not v.is_file()]: parser.error('Not found: '+', '.join(missing))
    with ProcessPoolExecutor(min(4,len(videos))) as pool: results=list(pool.map(analyze,[(str(v),corners,size) for v in videos]))
    print(f"{'video':24s} {'steady':>7s} {'peak':>6s} {'dist':>6s} {'side':>9s} {'radius':>7s}  note")
    for r in results:
        if 'error' in r: print(f"{r['video'][:24]:24s} {r['error']}");continue
        note='' if r['direction'] in {'straight'} or r.get('radius_reliable') else 'radius unreliable: drive longer'
        print(f"{r['video'][:24]:24s} {r['steady_cm_s']:7.1f} {r['peak_cm_s']:6.1f} {r['distance_cm']:6.1f} {r['direction']:>9s} "
              f"{r['radius_cm'] if r['radius_cm'] else '-':>7}  {note}")
    out=videos[0].parent/'results';out.mkdir(exist_ok=True)
    (out/'measurements.json').write_text(json.dumps(results,indent=2),encoding='utf-8')
    with (out/'measurements.csv').open('w',newline='',encoding='utf-8') as file:
        writer=csv.DictWriter(file,sorted({k for r in results for k in r}),restval='');writer.writeheader();writer.writerows(results)
    print('Check pictures and tables:',out)
    raise SystemExit(1 if any('error' in r for r in results) else 0)
