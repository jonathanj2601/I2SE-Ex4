"""Read-only validation of timing correspondence and required recording artifacts."""
from pathlib import Path
import csv
import json
import math

import av


def video_times(path):
    with av.open(str(path)) as video:
        stream=video.streams.video[0]
        size=(stream.codec_context.width,stream.codec_context.height)
        stamps=[float(f.pts*f.time_base) for f in video.decode(stream) if f.pts is not None]
    return size,stamps


def verify_session(directory):
    directory=Path(directory)
    manifest=json.loads((directory/'session.json').read_text(encoding='utf-8'))
    errors=[];warnings=[]
    with (directory/'telemetry.csv').open(encoding='utf-8',newline='') as file:
        reader=csv.DictReader(file)
        if reader.fieldnames!=['time','frame','wheel','speed']:
            raise ValueError('CSV must contain exactly time,frame,wheel,speed')
        rows=list(reader)
    times=[float(r['time']) for r in rows];ids=[int(r['frame']) for r in rows]
    if not all(math.isfinite(float(r[key])) for r in rows for key in ('time','wheel','speed')):
        errors.append('non-finite CSV values')
    if any(b<=a for a,b in zip(times,times[1:])) or any(b<=a for a,b in zip(ids,ids[1:])):
        errors.append('CSV frame numbers/times do not increase')
    if any(not 0<=float(r[key])<=100 for r in rows for key in ('wheel','speed')):
        errors.append('CSV controls exceed normalized 0–100 units')
    if len(rows)!=manifest['written_frames'] or manifest['accepted_frames']!=manifest['written_frames']:
        errors.append('recording frame counts do not match')
    if manifest['error']: errors.append('writer error: '+manifest['error'])
    if not rows:
        return {'valid':not errors,'frames':0,'errors':errors,'warnings':['empty session; no video evidence']}
    diagnostics=[json.loads(line) for line in (directory/'diagnostics.jsonl').read_text(encoding='utf-8').splitlines()]
    if len(diagnostics)!=len(rows) or [d['frame'] for d in diagnostics]!=ids:
        errors.append('diagnostic frame IDs do not match CSV')
    overlay_size,overlay=video_times(directory/'overlay.mp4')
    if len(overlay)!=len(times) or any(abs(a-b)>1e-5 for a,b in zip(overlay,times)):
        errors.append('overlay timestamps do not match CSV')
    encoded=(directory/'original.mp4').exists()
    original_size,original=video_times(directory/('original.mp4' if encoded else 'original.nut'))
    if original_size!=overlay_size: errors.append('native source/overlay resolutions differ')
    expected=times
    if encoded:
        bitstream=json.loads((directory/'original.bitstream.json').read_text(encoding='utf-8'))
        if bitstream['error']: errors.append('encoded writer error: '+bitstream['error'])
        offset=bitstream['presentation_offset_s']
        expected=[d['source_pts_s']+offset for d in diagnostics]
    if original:
        import bisect
        for stamp in expected:
            i=bisect.bisect_left(original,stamp)
            if min(abs(original[j]-stamp) for j in {max(0,i-1),min(i,len(original)-1)})>1e-5:
                errors.append('source video is missing a corresponding CSV frame');break
    else: errors.append('original video contains no decoded frames')
    if len(original)!=len(times):
        warnings.append(f'Original has {len(original)} frames; overlay/CSV have {len(times)}. Inspect encoded reorder/start/stop boundaries.')
    return {'valid':not errors,'frames':len(rows),'original_frames':len(original),
            'native_resolution':list(original_size),'errors':errors,'warnings':warnings}
