from dataclasses import asdict

import cv2
import numpy as np
import pytest

from racecar.calibration.camera import (LensCalibration,Undistorter,board_points,
                                        detect_boards,fit_ground_plane,fit_lens)


def test_lens_model_comparison_uses_heldout_views_and_native_resolution(tmp_path):
    obj=board_points()
    k=np.array([[390.,0,320],[0,400,180],[0,0,1]])
    distortion=np.array([-.15,.04,.001,-.002,0.])
    images=[]
    for i in range(12):
        r=np.array([.10*(i%3-1),.12*(i%4-1.5),.06*(i%2)])
        t=np.array([-.22+.09*(i%4),-.16+.08*(i//4),.60+.035*(i%3)])
        projected,_=cv2.projectPoints(obj,r,t,k,distortion)
        images.append(projected)
    result,report=fit_lens(images,(640,360))
    assert result.heldout_views==3 and result.training_views==9
    assert result.heldout_rms_px<.05
    assert not set(report['training_indices']) & set(report['heldout_indices'])
    path=tmp_path/'lens.json';result.save(path)
    loaded=LensCalibration.load(path)
    assert asdict(loaded)==asdict(result)
    undistorter=Undistorter(loaded)
    assert undistorter.apply(np.zeros((360,640,3),np.uint8)).shape==(360,640,3)
    with pytest.raises(ValueError): undistorter.apply(np.zeros((180,320,3),np.uint8))


def test_board_detector_on_original_generated_target(tmp_path):
    image=np.full((520,700),255,np.uint8)
    for y in range(7):
        for x in range(10):
            image[40+y*60:40+(y+1)*60,40+x*60:40+(x+1)*60]=0 if (x+y)%2==0 else 255
    path=tmp_path/'board.png';cv2.imwrite(str(path),image)
    corners,size,paths=detect_boards([path])
    assert size==(700,520) and len(corners)==len(paths)==1
    assert corners[0].shape==(54,1,2)


def test_insufficient_and_repeated_calibration_views_are_rejected():
    points=np.zeros((54,1,2))
    with pytest.raises(ValueError): fit_lens([points],(640,360))
    with pytest.raises(ValueError): fit_lens([points]*8,(640,360))


def test_ground_calibration_validates_heldout_measurements_and_degeneracy():
    pixels=np.array([[x,y] for y in [.55,.7,.85] for x in [.25,.5,.75]])
    expected=np.array([[0,-.3,.5],[.4,0,-.2],[0,1,.1]])
    ground=cv2.perspectiveTransform(pixels.reshape(1,-1,2),expected).reshape(-1,2)
    fitted,report=fit_ground_plane(pixels,ground)
    np.testing.assert_allclose(fitted/fitted[2,2],expected/expected[2,2],atol=5e-5)
    assert report['heldout_max_m']<1e-5
    with pytest.raises(ValueError): fit_ground_plane(np.zeros((8,2)),np.zeros((8,2)))
    ground[0]+=.1
    with pytest.raises(ValueError): fit_ground_plane(pixels,ground)
