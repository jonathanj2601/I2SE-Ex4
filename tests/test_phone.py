"""Speed and radius from a synthetic phone video with perspective. No hardware."""
from fractions import Fraction

import av
import cv2
import numpy as np
import pytest

from racecar import phone

CORNERS=np.float32([(150,95),(1120,130),(1180,560),(95,520)])


def film(path,poses,fps=30,rotate=False):
    """A dark 8x5 cm car on a white 160x60 cm canvas with an inked track."""
    s=8;canvas=np.full((60*s,160*s,3),235,np.uint8)
    cv2.rectangle(canvas,(6*s,6*s),(154*s,54*s),(20,20,20),6);cv2.rectangle(canvas,(20*s,18*s),(140*s,42*s),(20,20,20),6)
    matrix=cv2.getPerspectiveTransform(np.float32([(0,0),(160*s,0),(160*s,60*s),(0,60*s)]),CORNERS)
    rng=np.random.default_rng(2)
    with av.open(str(path),'w') as output:
        stream=output.add_stream('libx264',rate=fps);stream.codec_context.width,stream.codec_context.height=1280,720;stream.codec_context.pix_fmt='yuv420p'
        stream.codec_context.options={'preset':'ultrafast','crf':'20'}
        for i,(x,y,heading) in enumerate(poses):
            world=canvas.copy();c,n=np.cos(heading),np.sin(heading)
            box=np.array([(4,2.5),(4,-2.5),(-4,-2.5),(-4,2.5)])@np.array([[c,n],[-n,c]])+(x,y)
            cv2.fillPoly(world,[np.int32(box*s)],(60,40,30))
            picture=cv2.warpPerspective(world,matrix,(1280,720),borderValue=(70,85,95))
            picture=np.clip(picture+rng.normal(0,3,picture.shape),0,255).astype(np.uint8)
            frame=av.VideoFrame.from_ndarray(picture,format='bgr24');frame.pts=i;frame.time_base=Fraction(1,fps)
            for packet in stream.encode(frame): output.mux(packet)
        for packet in stream.encode(): output.mux(packet)
    return path


def drive(x,y,heading,speed,radius,seconds,side=1,fps=30):
    """Still for one second, a run, then still again. side=1 turns right on screen."""
    poses=[(x,y,heading)]*fps
    for _ in range(round(seconds*fps)):
        heading+=side*speed/fps/radius if radius else 0.
        x+=speed/fps*np.cos(heading);y+=speed/fps*np.sin(heading);poses.append((x,y,heading))
    return poses+[poses[-1]]*fps


@pytest.mark.parametrize('speed,radius,side,start',[(20.,18.,1,(60.,15.,0.)),(12.,25.,-1,(60.,45.,0.)),(25.,None,1,(30.,30.,0.))])
def test_speed_and_radius_are_recovered_from_canvas_corners(tmp_path,speed,radius,side,start):
    path=film(tmp_path/'run.mp4',drive(*start,speed,radius,1.8,side))
    scene=phone.empty_scene(path);corners=phone.find_canvas(scene)
    assert corners is not None and np.abs(corners-CORNERS).max()<12
    track=phone.follow(path,corners,scene=scene);spans=phone.runs(track)
    assert len(spans)==1
    result=phone.measure(track,spans[0])
    assert result['steady_cm_s']==pytest.approx(speed,rel=.06)
    assert result['start_s']==pytest.approx(1.,abs=.15)
    if radius is None: assert result['direction']=='straight'
    else:
        assert result['direction']==('right' if side>0 else 'left') and result['radius_reliable']
        assert result['radius_cm']==pytest.approx(radius,rel=.08)


def test_a_canvas_cut_by_the_picture_is_not_guessed():
    scene=np.full((720,1280,3),(70,85,95),np.uint8);cv2.fillPoly(scene,[np.int32([(-50,95),(1120,130),(1180,560),(-60,520)])],(235,)*3)
    assert phone.find_canvas(scene) is None


def test_a_car_that_never_moves_gives_no_run(tmp_path):
    path=film(tmp_path/'still.mp4',[(60.,30.,0.)]*45)
    try: track=phone.follow(path,CORNERS)
    except ValueError: return  # Part of the learned scene: also no measurement.
    assert phone.runs(track)==[]


def test_two_clocks_are_aligned_by_speed_and_unclear_matches_are_visible():
    import sys;from pathlib import Path
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
    from combine_videos import align
    rng=np.random.default_rng(5);t=np.arange(0,30,.04)
    speed=np.where((t>4)&(t<26),18+7*np.sin(t*.9)+4*np.sin(t*2.3+1),0.)
    own=(t,np.maximum(0,speed+rng.normal(0,2,len(t))))
    seen=(np.arange(0,33,1/30),np.maximum(0,np.interp(np.arange(0,33,1/30)-2.4,t,speed)*7+rng.normal(0,8,990)))
    offset,score,margin=align(seen,own)
    assert offset==pytest.approx(2.4,abs=.06) and score>.9 and margin>.05
    _,score,_=align((t,np.abs(rng.normal(0,1,len(t)))),own)
    assert score<.6


def test_combined_video_keeps_real_time(tmp_path):
    from combine_videos import combine
    path=film(tmp_path/'a.mp4',drive(60.,15.,0.,20.,18.,1.))
    out=tmp_path/'out.mp4';seconds=combine(path,path,.5,out,start=.5,end=2.5,height=180)
    with av.open(str(out)) as video:
        pictures=[float(f.pts*f.time_base) for f in video.decode(video=0)]
    assert seconds==pytest.approx(2.,abs=.07) and pictures[-1]==pytest.approx(seconds-1/30,abs=.01)
