"""Floor motion and the remembered road, on synthetic floors. No hardware."""
import cv2
import numpy as np
import pytest

from racecar.perception.ground import DEFAULT_HORIZON,FOCAL
from racecar.perception.motion import (AXLE_BEHIND_CAMERA_CM,CAMERA_HEIGHT_CM,FloorMotion,Motion,
                                       RoadMemory,moved)

W,H,PX=640,360,8


@pytest.fixture(scope='module')
def floor():
    noise=np.random.default_rng(4).normal(0,1,(80*PX,80*PX)).astype(np.float32)
    noise=cv2.GaussianBlur(noise,(0,0),5)
    return np.clip(170+noise/noise.std()*22,0,255).astype(np.float32)


def view(floor,x,z,yaw):
    """Camera picture for a rear axle at (x,z) cm on the floor, heading `yaw` right of +z."""
    v,u=np.mgrid[0:H,0:W].astype(np.float32);focal=FOCAL*W
    ahead=focal*CAMERA_HEIGHT_CM/np.maximum(v-DEFAULT_HORIZON*H,1);side=(u-W/2)*ahead/focal
    ahead=ahead+AXLE_BEHIND_CAMERA_CM
    c,s=np.cos(yaw),np.sin(yaw)
    across,along=((x+side*c+ahead*s)*PX).astype(np.float32),((z-side*s+ahead*c)*PX).astype(np.float32)
    return cv2.remap(floor,across,along,cv2.INTER_LINEAR,borderValue=170).round().astype(np.uint8)


@pytest.mark.parametrize('forward,yaw',[(.3,.0),(.9,.05),(.6,-.04),(0.,0.)])
def test_motion_measures_travel_and_turning(floor,forward,yaw):
    motion=FloorMotion();x=z=heading=0.;x,z=40.,15.;seen=[]
    for i in range(8):
        seen.append(motion.update(view(floor,x,z,heading),0,i*.04))
        heading+=yaw/2;x+=forward*np.sin(heading);z+=forward*np.cos(heading);heading+=yaw/2
    assert seen[0] is None and all(m.reliable for m in seen[1:])
    assert np.mean([m.forward_cm for m in seen[1:]])==pytest.approx(forward,abs=.05)
    assert np.mean([m.yaw_rad for m in seen[1:]])==pytest.approx(yaw,abs=.006)


def test_a_floor_without_texture_is_not_reported_as_measured():
    motion=FloorMotion();blank=np.full((H,W),170,np.uint8)
    motion.update(blank,0,0.)
    assert not motion.update(blank,0,.04).reliable


def test_a_long_pause_between_frames_gives_no_motion(floor):
    motion=FloorMotion();picture=view(floor,40,15,0)
    motion.update(picture,0,0.)
    assert motion.update(picture,0,1.) is None


def test_moved_points_follow_an_arc():
    # A quarter circle to the right of radius 10 ends at (10,10), heading +x.
    p=moved(np.array([[10.,10.],[14.,10.],[10.,8.]]),10*np.pi/2,np.pi/2)
    assert np.allclose(p,[[0,0],[0,4],[2,0]],atol=1e-6)


def remembered(half=6.2):
    memory=RoadMemory();memory.remember([[0.,z] for z in range(12,30,3)],half);return memory


def test_dashes_confirm_only_the_remembered_road():
    memory=remembered();edge=[[-6.2,z] for z in (14.,17.,20.)]
    assert memory.offset([[.5,14.],[.6,20.]])==pytest.approx(.55,abs=.01)
    assert memory.offset([[4.,14.],[4.,20.]]) is None          # Elsewhere.
    assert memory.offset([[.5,14.]]) is None                   # One dash alone.
    assert memory.offset([[.5,14.]],[edge]) is not None        # One dash and the lane edge.
    assert memory.offset([]) is None


def test_remembered_road_ends_by_distance_or_unmeasured_motion():
    memory=remembered()
    memory.advance(Motion(RoadMemory.LIMIT_CM-1,0.,.04,True));assert memory.path is not None
    memory.advance(Motion(2.,0.,.04,True));assert memory.path is None
    memory=remembered();memory.advance(Motion(.5,0.,.04,False));assert memory.path is None  # Never measured.


def test_the_place_of_the_car_in_a_turn_comes_from_the_dashes_it_passed():
    # Run 20261229_182946: the nearest visible dash pointed .83 half lanes beside a car inside its lane.
    angle=np.linspace(0,1.7,18);road=np.column_stack((20*(1-np.cos(angle)),6+20*np.sin(angle)));memory=RoadMemory()
    memory.remember(road,6.2);forward=0.
    for _ in range(12): memory.advance(Motion(1.,.05,.04,True))
    ahead=memory.path[memory.path[:,1]>14.];memory.remember(ahead,6.2)
    assert memory.offset(ahead) is None and memory.offset(ahead,trail=True) is not None
    # Measured motion alone never puts a car back that the visible dashes show outside.
    beside=ahead-[3.,0.];memory.path=beside
    assert memory.offset(beside,trail=True) is None


def tight_turn(radius=14.,seen=.5):
    angle=np.linspace(seen,seen+.8,6);return np.column_stack((radius*(1-np.cos(angle)),6+radius*np.sin(angle)))


def test_one_dash_is_enough_only_exactly_on_a_remembered_tight_turn():
    # The end turns show one dash at a time.
    memory=RoadMemory();road=tight_turn();memory.remember(road,6.2)
    assert memory.offset(road[2:3]) is not None
    assert memory.offset(road[2:3]+[[1.5,-1.5]]) is None
    straight=remembered();assert straight.offset([[0.,14.]]) is None


@pytest.mark.parametrize('inside',[2.,-.5])
def test_the_solid_line_seen_beside_the_car_decides_in_a_wide_turn(inside):
    # Run 20261229_185433: stopped 1.1-2.5 cm inside the line of a lane that is wider in the turn.
    road=np.array([[-6.5,z] for z in (14.,17.,20.,23.)]);line=[[inside,z] for z in np.linspace(0.,6.,13)]
    memory=RoadMemory();memory.remember(road,5.8);assert memory.offset(road,trail=True) is None
    memory=RoadMemory();memory.remember(road,5.8,[[],line])
    assert (memory.offset(road,trail=True) is not None)==(inside>.8)  # Past the line: still a lane exit.


def test_fresh_dashes_correct_the_carried_road_but_never_renew_its_distance_limit():
    memory=remembered();memory.advance(Motion(5.,0.,.04,True));before=memory.travelled
    memory.extend([[1.,14.]]);assert memory.travelled==before and memory.path[:,0]==pytest.approx(.5)
    end=len(memory.path);memory.extend([[4.,14.]]);assert len(memory.path)==end and memory.path[:,0]==pytest.approx(.5)


def test_one_unreliable_motion_estimate_does_not_erase_the_road():
    # Real runs 20261229_173648 and _174357: it did, and the next frames stopped the car.
    memory=RoadMemory();memory.advance(Motion(.5,.01,.04,True));memory.remember([[0.,z] for z in range(12,30,3)],6.2)
    memory.advance(Motion(9.,1.,.04,False))
    assert memory.travelled==pytest.approx(.5) and memory.offset([[0.,14.],[0.,20.]]) is not None
    for _ in range(8): memory.advance(Motion(.5,0.,.04,False))
    assert memory.path is None


def test_remembered_road_is_refused_once_the_car_is_near_the_lane_edge():
    memory=RoadMemory();memory.remember([[5.5,z] for z in range(12,30,3)],6.2)
    assert memory.offset([[5.5,14.],[5.5,20.]]) is None
