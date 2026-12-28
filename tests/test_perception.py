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


@pytest.mark.parametrize("style",["white","pink","dark"])
def test_same_surface_inside_and_outside_boundaries(style):
    result = RoadPerception().process(road(style),timestamp_s=0)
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
    assert model.process(road("white"),timestamp_s=0).state=="measured"
    blank=np.full((360,640,3),128,np.uint8)
    assert model.process(blank,timestamp_s=1).state=="unknown"


def test_short_dash_gap_uses_fresh_boundaries_but_inference_expires():
    model=RoadPerception()
    assert model.process(road('white'),timestamp_s=0).state=='measured'
    gap=road('white')
    cv2.rectangle(gap,(300,190),(340,359),(235,235,235),-1)
    inferred=model.process(gap,timestamp_s=.1)
    assert inferred.state=='inferred'
    assert all(abs(x-.5)<.03 for x,y in inferred.center)
    assert model.process(gap,timestamp_s=1).state=='unknown'


def test_boundaries_alone_cannot_bootstrap_a_track():
    image=road('white')
    cv2.rectangle(image,(300,190),(340,359),(235,235,235),-1)
    assert RoadPerception().process(image,timestamp_s=0).state=='unknown'


def test_one_boundary_requires_recent_matching_dash_evidence():
    model=RoadPerception()
    assert model.process(road('white'),timestamp_s=0).state=='measured'
    partial=road('white')
    partial[:,400:]=(235,235,235)
    result=model.process(partial,timestamp_s=.05)
    assert result.state=='measured' and result.confidence<=.68
    assert RoadPerception().process(partial,timestamp_s=0).state=='unknown'
    model.reset()
    assert model.process(partial,timestamp_s=.05).state=='unknown'


def test_single_edge_does_not_attach_to_a_distant_parallel_dash_chain():
    model=RoadPerception()
    model.process(road('white'),timestamp_s=0)
    adjacent=road('white')
    adjacent[:,300:]=(235,235,235)
    for y in [210,235,265,300,340]:
        cv2.line(adjacent,(450,y),(450,y+10),(15,15,15),4)
    result=model.process(adjacent,timestamp_s=.05)
    assert result.state!='measured'
