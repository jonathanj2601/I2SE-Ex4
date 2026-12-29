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
    assert result.state=='measured'
    assert min(y for _,y in result.center)>HORIZON
    blank=track(furniture=True);blank[round(HORIZON*360)+8:]=PAPER
    assert drive(learned,[blank]*8,15).state=='unknown'


@pytest.mark.parametrize('phase',np.linspace(0,1,8))
def test_every_dash_phase_stays_measured_while_driving_straight(learned,phase):
    # A dash cut by the picture edge, or looking square, used to stop the car.
    assert drive(learned,[track(phase=phase)],12).state=='measured'


@pytest.mark.parametrize('offset',[-1.5,1.5])
def test_edge_leaving_the_picture_is_expected_when_off_center(learned,offset):
    result=drive(learned,[track(offset=offset*k/6) for k in range(1,7)]+[track(offset=offset)]*3,12)
    assert result.state=='measured'


@pytest.mark.parametrize('bend',[-.16,.16])
def test_curve_with_inner_edge_outside_the_picture_is_tracked(learned,bend):
    ramp=[track(bend=bend*k/10,phase=-.05*k) for k in range(1,11)]
    result=drive(learned,ramp+[track(bend=bend)]*3,12)
    assert result.state=='measured'
    assert (result.center[-1][0]-result.center[0][0])*bend>0


@pytest.mark.parametrize('side',[-1,1])
def test_car_outside_its_lane_is_never_reported_as_on_track(learned,side):
    for i,offset in enumerate(np.linspace(0,3.4,60)):
        result=drive(learned,[track(offset=side*offset)],12+i)
        assert offset<=LANE or result.state in {'unknown','predicted'}
    assert drive(learned,[track(offset=side*3.4)]*6,72).state=='unknown'


def test_clear_dashes_and_one_edge_keep_the_road_but_cannot_start_it(learned):
    # The owner's rule: one missing edge must not outweigh continuous clear dashes.
    assert drive(learned,[track(right=False)]*20,12).state=='measured'
    learned.memory.reset();learned.previous=None
    assert drive(learned,[track(right=False)]*20,32).state not in {'measured','inferred'}


@pytest.mark.parametrize('side',[-1,1])
def test_a_lane_twice_as_wide_on_one_side_does_not_stop_clear_dashes(learned,side):
    # Real runs 20261229_173648 and _174357: 1.5 half lanes outside and .73 inside.
    def uneven(ratio):
        image=track(left=False,right=False);z=np.linspace(1.7,14,120)
        for edge in (-1,1): draw(image,0*z+edge*LANE*(1+ratio*.55 if edge==side else 1-ratio*.27),z,INK,WIDTH)
        return image
    frames=[uneven(k/10) for k in range(1,11)]+[uneven(1)]*30
    assert all(learned.process(f,12+i,(12+i)*.04).state=='measured' for i,f in enumerate(frames))


def test_a_pencil_line_is_never_a_lane_edge_and_never_stops_clear_dashes(learned):
    # Run 20261229_182946: a pencil line inside the lane took the place of the inner edge.
    image=track(right=False);z=np.linspace(1.7,14,120);draw(image,0*z+.6*LANE,z,(165,165,165),.05)
    # As dark as .46 of the ink here; the pencil of that run had a median of .40.
    for i in range(30):
        result=learned.process(image,12+i,(12+i)*.04)
        assert result.state=='measured' and not result.right


def test_dashes_alone_keep_the_road(learned):
    assert all(learned.process(track(left=False,right=False),12+i,(12+i)*.04).state=='measured' for i in range(20))


def test_lost_dashes_end_the_road_even_with_both_edges(learned):
    image=track();path=np.linspace(1.2,14,120);draw(image,0*path,path,PAPER,3*WIDTH)
    states=[learned.process(image,12+i,(12+i)*.04).state for i in range(25)]
    assert 'measured' not in states and states[-1]=='unknown'


@pytest.mark.parametrize('side',[-1,1])
def test_leaving_the_lane_with_one_edge_missing_is_still_a_loss(learned,side):
    for i,offset in enumerate(np.linspace(0,3.4,60)):
        result=drive(learned,[track(offset=side*offset,left=side>0,right=side<0)],12+i)
        assert offset<=LANE or result.state in {'unknown','predicted'}


def test_pencil_lines_and_smudge_do_not_move_the_center(learned):
    clean=drive(learned,[track()],12).center
    marked=drive(learned,[track(pencil=True,smudge=True)]*3,13)
    assert marked.state=='measured'
    x=[np.interp([.65,.75,.88],*zip(*sorted((y,x) for x,y in c))) for c in (clean,marked.center)]
    np.testing.assert_allclose(x[0],x[1],atol=.012)


def test_pencil_alone_is_not_a_track():
    image=np.full((360,640,3),PAPER,np.uint8);z=np.linspace(1.7,14,120)
    for x in (-LANE,LANE): draw(image,0*z+x,z,(205,205,205),.10)
    for start in np.arange(1.2,14,PITCH):
        dash=np.linspace(start,start+DASH,6);draw(image,0*dash,dash,(205,205,205),WIDTH)
    assert drive(RoadPerception(),[image]*6).state=='unknown'


def test_irregular_edges_have_no_consistent_horizon():
    center=[(.45,.95),(.40,.70),(.40,.65),(.42,.62)]
    left=[(.30,.62),(.36,.70),(.25,.76),(.35,.82),(.22,.95)]
    right=[(.41,.62),(.50,.70),(.45,.76),(.95,.82),(.75,.95)]
    assert GroundGeometry().find_horizon(center,left,right,ASPECT)[1]>.25


def test_reset_forgets_the_learned_camera(learned):
    learned.reset()
    assert not learned.ground.ready and learned.ground.horizon is None


def test_two_long_hand_drawn_dashes_carry_the_shape_of_a_bend(learned):
    # Track 1 dashes are up to 7 cm long, so a bend shows only two of them.
    image=np.full((360,640,3),PAPER,np.uint8);image[:round(HORIZON*360)+8]=(150,150,150)
    path=lambda z:.10*z*z/2;z=np.linspace(1.7,6,80)
    for side in (-1,1): draw(image,path(z)+side*LANE,z,INK,WIDTH)
    for start in (1.75,3.4):
        dash=np.linspace(start,start+1.25,12);draw(image,path(dash),dash,INK,WIDTH)
    ramp=[track(bend=.10*k/8,phase=-.05*k) for k in range(1,9)]
    result=drive(learned,ramp+[image]*4,12)
    assert result.state=='measured' and len(result.center)>=4


def test_solid_edge_needs_length_side_and_distance(learned):
    ground=learned.ground;z=np.linspace(2,9,200)
    image=lambda x,z:(camera(x,z)/(640,360))
    road=image(np.zeros(6),np.linspace(2,8,6))
    assert len(ground.solid_edge(road,image(0*z+LANE,z),ASPECT,1))>=4
    assert not ground.solid_edge(road,image(0*z+LANE,z),ASPECT,-1)      # Wrong side.
    assert not ground.solid_edge(road,image(0*z+.3*LANE,z),ASPECT,1)    # Beside the dashes.
    assert not ground.solid_edge(road,image(0*z+3*LANE,z),ASPECT,1)     # Another lane.
    short=np.linspace(4,4+DASH,200)
    assert not ground.solid_edge(road,image(0*short+LANE,short),ASPECT,1)  # A dash, not an edge.


def test_ink_color_is_locked_once_the_road_is_known(learned):
    inverted=255-track()
    assert drive(learned,[inverted]*6,12).state!='measured'
