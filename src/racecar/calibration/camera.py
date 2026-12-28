"""Fit lens models on training views and compare on held-out views."""
from dataclasses import asdict, dataclass
from pathlib import Path
import json

import cv2
import numpy as np


@dataclass
class LensCalibration:
    model: str
    width: int
    height: int
    matrix: list
    distortion: list
    training_rms_px: float
    heldout_rms_px: float
    training_views: int
    heldout_views: int

    def __post_init__(self):
        k=np.asarray(self.matrix,float);d=np.asarray(self.distortion,float)
        if self.model not in {'pinhole','fisheye'} or min(self.width,self.height)<=0:
            raise ValueError('Invalid lens model or image dimensions')
        if k.shape!=(3,3) or not np.isfinite(k).all() or k[0,0]<=0 or k[1,1]<=0:
            raise ValueError('Invalid intrinsic matrix')
        if d.size!=(4 if self.model=='fisheye' else 5) or not np.isfinite(d).all():
            raise ValueError('Invalid distortion coefficients')
        if not np.allclose(k[2],[0,0,1]):
            raise ValueError('Invalid homogeneous intrinsic matrix')
        if not np.isfinite([self.training_rms_px,self.heldout_rms_px]).all():
            raise ValueError('Reprojection errors must be finite')

    def save(self,path):
        path=Path(path);path.parent.mkdir(parents=True,exist_ok=True)
        path.write_text(json.dumps(asdict(self),indent=2),encoding='utf-8')

    @classmethod
    def load(cls,path):
        return cls(**json.loads(Path(path).read_text(encoding='utf-8')))


class Undistorter:
    def __init__(self,calibration):
        self.calibration=calibration
        size=(calibration.width,calibration.height)
        k=np.asarray(calibration.matrix,float);d=np.asarray(calibration.distortion,float)
        if calibration.model=='fisheye':
            self.maps=cv2.fisheye.initUndistortRectifyMap(k,d,np.eye(3),k,size,cv2.CV_32FC1)
        else:
            self.maps=cv2.initUndistortRectifyMap(k,d,None,k,size,cv2.CV_32FC1)

    def apply(self,image):
        if image.shape[:2]!=(self.calibration.height,self.calibration.width):
            raise ValueError('Calibration resolution mismatch; crop/resize equivalence is not assumed')
        return cv2.remap(image,*self.maps,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT)


def board_points(columns=9,rows=6,square_m=.025):
    if min(columns,rows)<3 or not np.isfinite(square_m) or square_m<=0:
        raise ValueError('Board dimensions and measured square size must be positive')
    points=np.zeros((columns*rows,3),np.float64)
    points[:,:2]=np.mgrid[0:columns,0:rows].T.reshape(-1,2)*square_m
    return points


def detect_boards(paths,columns=9,rows=6):
    corners=[];accepted=[];size=None
    for path in paths:
        image=cv2.imread(str(path),cv2.IMREAD_GRAYSCALE)
        if image is None: raise ValueError(f'Cannot read local calibration image: {path}')
        current=(image.shape[1],image.shape[0])
        if size is not None and current!=size:
            raise ValueError('Calibration images must share native resolution')
        size=current
        found,points=cv2.findChessboardCornersSB(image,(columns,rows),cv2.CALIB_CB_NORMALIZE_IMAGE)
        if found:
            corners.append(points.astype(np.float64).reshape(-1,1,2));accepted.append(str(path))
    return corners,size,accepted


def _fit(model,objects,images,size):
    if model=='pinhole':
        rms,k,d,_,_=cv2.calibrateCamera([p.astype(np.float32) for p in objects],
                                       [p.astype(np.float32) for p in images],size,None,None)
    else:
        k=np.array([[size[0],0,size[0]/2],[0,size[0],size[1]/2],[0,0,1]],float)
        rms,k,d,_,_=cv2.fisheye.calibrate([p.reshape(1,-1,3) for p in objects],
            [p.reshape(1,-1,2) for p in images],size,k,np.zeros((4,1)),
            flags=cv2.fisheye.CALIB_RECOMPUTE_EXTRINSIC|cv2.fisheye.CALIB_FIX_SKEW,
            criteria=(cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_MAX_ITER,100,1e-8))
    return rms,k,d


def _heldout_error(model,k,d,objects,images):
    errors=[]
    for obj,img in zip(objects,images):
        if model=='fisheye':
            normalized=cv2.fisheye.undistortPoints(img.reshape(-1,1,2),k,d)
            ok,rvec,tvec=cv2.solvePnP(obj,normalized,np.eye(3),None)
            projected,_=cv2.fisheye.projectPoints(obj.reshape(-1,1,3),rvec,tvec,k,d)
        else:
            ok,rvec,tvec=cv2.solvePnP(obj,img.reshape(-1,1,2),k,d)
            projected,_=cv2.projectPoints(obj,rvec,tvec,k,d)
        if not ok: raise ValueError('Held-out pose estimation failed')
        errors.extend(np.sum((projected.reshape(-1,2)-img.reshape(-1,2))**2,axis=1))
    return float(np.sqrt(np.mean(errors)))


def fit_lens(corners,size,*,columns=9,rows=6,square_m=.025):
    if size is None or len(corners)<8:
        raise ValueError('At least eight successfully detected diverse board views are required')
    obj=board_points(columns,rows,square_m)
    images=[np.asarray(p,np.float64).reshape(-1,2) for p in corners]
    if any(p.shape!=(len(obj),2) or not np.isfinite(p).all() for p in images):
        raise ValueError('Invalid detected corner array')
    centroids=np.array([p.mean(axis=0) for p in images])
    if np.any(np.ptp(centroids,axis=0)/np.array(size)<.12):
        raise ValueError('Board positions lack spatial diversity; capture additional views')
    test=[i for i in range(len(images)) if i%4==0]
    train=[i for i in range(len(images)) if i not in test]
    reports={};fitted={}
    for model in ('pinhole','fisheye'):
        try:
            rms,k,d=_fit(model,[obj for _ in train],[images[i] for i in train],size)
            error=_heldout_error(model,k,d,[obj for _ in test],[images[i] for i in test])
            result=LensCalibration(model,*size,k.tolist(),d.ravel().tolist(),float(rms),error,len(train),len(test))
            fitted[model]=result
            reports[model]={'training_rms_px':float(rms),'heldout_rms_px':error}
        except (cv2.error,ValueError) as exc:
            reports[model]={'error':str(exc)}
    if not fitted: raise ValueError(f'Neither lens model fitted successfully: {reports}')
    chosen=min(fitted,key=lambda m:fitted[m].heldout_rms_px)
    # Prefer the simpler conventional model unless the fisheye improvement is clear.
    if 'pinhole' in fitted and fitted['pinhole'].heldout_rms_px<=1.10*fitted[chosen].heldout_rms_px+.02:
        chosen='pinhole'
    result=fitted[chosen]
    if result.heldout_rms_px>3:
        raise ValueError(f'Held-out reprojection error exceeds the 3px engineering gate: {reports}')
    return result,{'chosen_model':chosen,'models':reports,'training_indices':train,'heldout_indices':test}


def fit_ground_plane(normalized_pixels,forward_right_m):
    pixels=np.asarray(normalized_pixels,float);ground=np.asarray(forward_right_m,float)
    if pixels.shape!=ground.shape or pixels.ndim!=2 or pixels.shape[1]!=2 or len(pixels)<8:
        raise ValueError('At least eight image/ground correspondences are required')
    if not np.isfinite(pixels).all() or not np.isfinite(ground).all() or np.any((pixels<0)|(pixels>1)):
        raise ValueError('Finite normalized image points and metric ground points required')
    test=np.arange(len(pixels))%4==0
    matrix,_=cv2.findHomography(pixels[~test],ground[~test],method=0)
    if matrix is None or abs(np.linalg.det(matrix))<1e-9:
        raise ValueError('Ground correspondences are degenerate')
    projected=cv2.perspectiveTransform(pixels[test].reshape(1,-1,2),matrix).reshape(-1,2)
    errors=np.linalg.norm(projected-ground[test],axis=1)
    if not np.isfinite(errors).all() or np.max(errors)>.02:
        raise ValueError('Held-out ground-plane error exceeds 2cm; check measurements')
    return matrix,{'heldout_error_m':errors.tolist(),'heldout_max_m':float(max(errors))}
