import cv2
import numpy as np
import pytest

from racecar.perception.metric import MetricCorridor
from racecar.simulation.world import TrackWorld


def setup_tracker():
    tracker=MetricCorridor(TrackWorld().camera_calibration())
    forward=np.linspace(.13,.6,9)
    center=tracker.image(np.column_stack((forward,np.zeros(9)))).tolist()
    left=tracker.image(np.column_stack((forward,np.full(9,-.14)))).tolist()
    right=tracker.image(np.column_stack((forward,np.full(9,.14)))).tolist()
    tracker.observe(center,left,right,0.)
    return tracker,center,left,right


def left_boundary(waypoints):
    image=np.full((360,640),230,np.uint8)
    points=np.array([(round(x*640),round(y*360)) for x,y in waypoints],np.int32)
    cv2.polylines(image,[points],False,10,4,cv2.LINE_AA)
    smooth=cv2.GaussianBlur(image,(3,3),0).astype(np.float32)
    contrast=smooth-cv2.GaussianBlur(smooth,(0,0),9)
    return contrast,cv2.Canny(image,65,160)


def test_metric_road_width_is_measured_from_image_geometry():
    tracker,_,_,_=setup_tracker()
    assert tracker.width==pytest.approx(.28,abs=.005)


def test_single_boundary_cannot_bootstrap_and_inferred_parts_are_explicit():
    tracker,center,left,_=setup_tracker()
    contrast,edges=left_boundary(left)
    result=tracker.infer(contrast,edges,.05)
    assert result is not None
    assert result.left and not result.right and result.inferred_right and not result.inferred_left
    assert all(abs(x-.5)<.06 for x,y in result.center)
    cold=MetricCorridor(tracker.matrix)
    assert cold.infer(contrast,edges,.05) is None


def test_width_expiry_and_missing_current_boundary_stop_inference():
    tracker,center,left,_=setup_tracker()
    contrast,edges=left_boundary(left)
    for time_s in np.arange(.1,2,.1):
        result=tracker.infer(contrast,edges,float(time_s))
        assert result is not None
        tracker.support(result.center,float(time_s))
    assert tracker.infer(contrast,edges,2.1) is None
    tracker,_,_,_=setup_tracker()
    assert tracker.infer(np.zeros_like(contrast),np.zeros_like(edges),.05) is None
