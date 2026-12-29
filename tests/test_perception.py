import cv2
import numpy as np
import pytest

from racecar.perception.vision import RoadPerception


def road(style):
    background, ink = {"white":((235,235,235),(15,15,15)),
                       "pink":((170,140,240),(12,12,12)),
                       "dark":((25,25,25),(235,235,235))}[style]
    image = np.full((360,640,3),background,dtype=np.uint8)
    cv2.line(image,(100,359),(265,185),ink,3)
    cv2.line(image,(540,359),(375,185),ink,3)
    for y in [210,235,265,300,340]:
        cv2.line(image,(320,y),(320,y+10),ink,4)
    return image


def acquire(model,image):
    for i in range(3):
        result=model.process(image,frame_id=i,timestamp_s=i*.04)
    return result


@pytest.mark.parametrize("style",["white","pink","dark"])
def test_same_surface_inside_and_outside_boundaries(style):
    result = acquire(RoadPerception(),road(style))
    assert result.state == "measured"
    assert result.confidence>.58
    assert len(result.center)>=3
    assert all(abs(x-.5)<.04 for x,y in result.center)
    assert result.left and result.right
    assert result.polarity == ("light-markings" if style=="dark" else "dark-markings")


def test_blank_image_is_unknown():
    result = RoadPerception().process(np.full((360,640,3),128,np.uint8))
    assert result.state=="unknown" and not result.center


def test_predictions_expire_instead_of_continuing_indefinitely():
    model=RoadPerception()
    assert acquire(model,road("white")).state=="measured"
    blank=np.full((360,640,3),128,np.uint8)
    assert model.process(blank,timestamp_s=1).state=="unknown"


def test_short_dash_gap_uses_fresh_boundaries_but_inference_expires():
    model=RoadPerception()
    assert acquire(model,road('white')).state=='measured'
    gap=road('white')
    cv2.rectangle(gap,(300,190),(340,359),(235,235,235),-1)
    inferred=model.process(gap,timestamp_s=.1)
    assert inferred.state=='inferred'
    assert all(abs(x-.5)<.03 for x,y in inferred.center)
    assert model.process(gap,timestamp_s=1).state=='unknown'


def test_boundaries_alone_cannot_bootstrap_a_track():
    image=road('white')
    cv2.rectangle(image,(300,190),(340,359),(235,235,235),-1)
    assert acquire(RoadPerception(),image).state=='unknown'


def test_one_boundary_requires_recent_matching_dash_evidence():
    model=RoadPerception()
    assert acquire(model,road('white')).state=='measured'
    partial=road('white')
    partial[:,400:]=(235,235,235)
    result=model.process(partial,timestamp_s=.13)
    assert result.state=='measured' and result.confidence<=.68
    assert acquire(RoadPerception(),partial).state=='unknown'
    model.reset()
    assert acquire(model,partial).state=='unknown'


def test_single_edge_does_not_attach_to_a_distant_parallel_dash_chain():
    model=RoadPerception()
    acquire(model,road('white'))
    adjacent=road('white')
    adjacent[:,300:]=(235,235,235)
    for y in [210,235,265,300,340]:
        cv2.line(adjacent,(450,y),(450,y+10),(15,15,15),4)
    result=model.process(adjacent,timestamp_s=.13)
    assert result.state!='measured'


def test_distant_markings_do_not_acquire_without_near_field_evidence():
    image=road('white')
    cv2.rectangle(image,(300,275),(340,359),(235,235,235),-1)
    assert acquire(RoadPerception(),image).state=='unknown'


def test_corridor_rejects_off_vehicle_and_crossed_boundary_pairs():
    center=[(.15,.6),(.15,.75),(.15,.9)]
    left=[(.1,.6),(.1,.75),(.1,.9)]
    right=[(.2,.6),(.2,.75),(.2,.9)]
    assert not RoadPerception._corridor_supported(center,left,right)
    assert not RoadPerception._corridor_supported(center,right,left)


def test_weak_gradient_fragments_cannot_acquire_from_area_alone():
    image=road('white')
    image[np.all(image==(15,15,15),axis=2)]=(198,198,198)
    assert acquire(RoadPerception(),image).state=='unknown'


def test_acquisition_requires_several_consistent_fresh_frames():
    model=RoadPerception()
    assert model.process(road('white'),frame_id=0,timestamp_s=0).state=='unknown'
    assert model.process(road('white'),frame_id=1,timestamp_s=.04).state=='unknown'
    assert model.process(road('white'),frame_id=2,timestamp_s=.08).state=='measured'
    model.reset()
    for i in range(3):
        assert model.process(road('white'),frame_id=i,timestamp_s=float(i)).state=='unknown'


def test_transverse_decorations_do_not_become_a_dashed_centerline():
    image=road('white')
    image[:,300:340]=(235,235,235)
    for y in [210,235,265,300,340]:
        cv2.line(image,(308,y),(332,y),(15,15,15),3)
    assert acquire(RoadPerception(),image).state=='unknown'


@pytest.mark.parametrize('style',['white','pink','dark'])
@pytest.mark.parametrize('gain',[.70,1.10])
def test_illumination_changes_preserve_geometric_center(style,gain):
    image=road(style).astype(np.float32)
    gradient=np.linspace(.85,1.05,image.shape[1],dtype=np.float32)[None,:,None]
    image=np.clip(image*gain*gradient,0,255).astype(np.uint8)
    result=acquire(RoadPerception(),image)
    assert result.state=='measured'
    assert all(abs(x-.5)<.04 for x,y in result.center)


@pytest.mark.parametrize('style',['white','pink','dark'])
def test_near_square_dashes_have_uninformative_axes_not_wrong_orientation(style):
    image=road(style)
    background,ink={'white':((235,235,235),(15,15,15)),
                    'pink':((170,140,240),(12,12,12)),
                    'dark':((25,25,25),(235,235,235))}[style]
    for y in (300,340):
        cv2.rectangle(image,(310,y-4),(330,y+16),background,-1)
        cv2.rectangle(image,(313,y),(327,y+14),ink,-1)
    assert acquire(RoadPerception(),image).state=='measured'
    # An uninformative PCA is accepted only with the established geometric gates.
    image[:,:280]=background
    assert acquire(RoadPerception(),image).state=='unknown'


def shifted_road(offset,shear=0.,width=1.):
    """The same white road seen from a car displaced sideways in its lane."""
    image=np.full((360,640,3),(235,235,235),np.uint8)
    def x(position,y): return round(320+(position*width+offset)*(y-127)*.95+shear*(y-359))
    cv2.line(image,(x(-1,359),359),(x(-1,185),185),(15,15,15),3)
    cv2.line(image,(x(1,359),359),(x(1,185),185),(15,15,15),3)
    for y in (205,222,243,270,306):
        cv2.line(image,(x(0,y),y),(x(0,y+12),y+12),(15,15,15),6)
    return image


def test_dash_far_from_image_center_is_valid_when_centered_in_its_lane():
    # Real failure 20261228_234435: the near dash passed 23% of the image width
    # from the center, although it was still in the middle of a visible lane.
    model=RoadPerception()
    assert acquire(model,shifted_road(-.45,width=.75)).state=='measured'
    for width,offset in [(1.,-.9),(1.1,-.95)]:
        checks=RoadPerception().process(shifted_road(offset,width=width),timestamp_s=0).evidence['failed_checks']
        assert not {'weak-dashed-chain','dash-outside-lane'}&set(checks)


def test_lane_position_follows_varying_width_and_requires_both_edges():
    left=[(.30,.6),(.20,.7),(.10,.8)];right=[(.50,.6),(.62,.7),(.74,.8)]
    assert abs(RoadPerception._lane_position((.42,.8),left,right)-.5)<1e-6
    # Beyond the last visible row the nearest tangents are extrapolated.
    assert abs(RoadPerception._lane_position((.43,.9),left,right)-.5)<.01
    assert RoadPerception._lane_position((.05,.8),left,right)<0
    assert RoadPerception._lane_position((.42,.8),left[:2],right) is None


def test_dash_chain_outside_its_lane_is_rejected():
    image=shifted_road(0.)
    image[:,300:340]=(235,235,235)
    for y in (205,222,243,270,306):
        cv2.line(image,(320+round((y-127)*.80),y),(320+round((y-115)*.80),y+12),(15,15,15),6)
    assert acquire(RoadPerception(),image).state=='unknown'


def test_faint_pencil_and_smudges_are_not_markings():
    model=RoadPerception()
    strength=np.zeros((360,640),np.float32);strength[250:290,300:312]=90;strength[300:330,310:322]=85
    strength[260:300,420:426]=22  # Pencil beside real ink.
    count,labels,stats,centers=cv2.connectedComponentsWithStats(np.uint8(strength>14)*255,8)
    ink=model._ink_contrast(strength,labels,stats,centers)
    assert ink>=80 and 22<ink*.45<80
    assert model._ink_contrast(strength*0,labels*0,stats[:1],centers[:1])==0
