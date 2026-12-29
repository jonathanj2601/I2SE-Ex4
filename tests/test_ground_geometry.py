"""Floor-based lane checks on a synthetic camera like the car's; no private media."""
import cv2
import numpy as np
import pytest

from racecar.perception.ground import GroundGeometry
from racecar.perception.vision import RoadPerception

HORIZON=.595;ASPECT=360/640
INK=(15,15,15);PAPER=(235,235,235);LANE=2.5  # Half lane, in camera heights.
WIDTH,DASH,PITCH=.17,.57,1.12  # Measured on the floor in the owner's recordings.


def camera(x,z):
    below=253/np.maximum(z,.05)
    return np.stack((320+np.asarray(x)*below,HORIZON*360+below),axis=-1)


def draw(image,x,z,color,width):
    """Fill a floor stripe so perspective sets its thickness and foreshortening."""
    x,z=np.asarray(x,float),np.asarray(z,float)
    outline=np.vstack((camera(x-width/2,z),camera(x+width/2,z)[::-1]))
    cv2.fillPoly(image,[np.round(outline*16).astype(np.int32)],color,cv2.LINE_AA,4)


def track(offset=0.,bend=0.,phase=0.,left=True,right=True,pencil=False,smudge=False,furniture=False):
    """Lane seen from a car `offset` right of its middle; bend is floor curvature."""
    image=np.full((360,640,3),PAPER,np.uint8);image[:round(HORIZON*360)+8]=(150,150,150)
    path=lambda z:bend*z*z/2-offset
    z=np.linspace(1.7,14,120)
    for side,present in ((-1,left),(1,right)):
        if present: draw(image,path(z)+side*LANE,z,INK,WIDTH)
    for start in np.arange(1.2+phase,14,PITCH):
        dash=np.linspace(start,start+DASH,6);draw(image,path(dash),dash,INK,WIDTH)
    if pencil:
        for shift in (-1.1,.9): draw(image,path(z)+shift+.12*z,z,(205,205,205),.10)
    if smudge: cv2.ellipse(image,(400,290),(26,7),10,0,360,(196,196,196),-1)
    if furniture:
        for x,y in ((300,196),(306,184),(330,190)): cv2.rectangle(image,(x,y),(x+14,y+7),INK,-1)
    return image


def drive(model,frames,start=0):
    for i,image in enumerate(frames,start): result=model.process(image,i,i*.04)
    return result


@pytest.fixture
def learned():
    model=RoadPerception()
    result=drive(model,[track(phase=-.05*i) for i in range(12)])
    assert result.state=='measured' and model.ground.ready
    return model


def test_horizon_and_lane_scale_are_learned_from_a_straight(learned):
    assert abs(learned.ground.horizon-HORIZON)<.012
    assert abs(learned.ground.half_width-LANE)<.25


def test_nothing_above_the_horizon_can_be_a_track_marking(learned):
    # Real frames 20261228_234435 #294, #295, #298: a cabinet joined the chain.
    result=drive(learned,[track(furniture=True)]*3,12)
    assert min(y for _,y in result.center)>HORIZON
    blank=track(furniture=True);blank[round(HORIZON*360)+8:]=PAPER
    assert drive(learned,[blank]*8,15).state=='unknown'


def test_irregular_edges_have_no_consistent_horizon():
    center=[(.45,.95),(.40,.70),(.40,.65),(.42,.62)]
    left=[(.30,.62),(.36,.70),(.25,.76),(.35,.82),(.22,.95)]
    right=[(.41,.62),(.50,.70),(.45,.76),(.95,.82),(.75,.95)]
    assert GroundGeometry().find_horizon(center,left,right,ASPECT)[1]>.25


def test_reset_forgets_the_learned_camera(learned):
    learned.reset()
    assert not learned.ground.ready and learned.ground.horizon is None
