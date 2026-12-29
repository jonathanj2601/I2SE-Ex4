"""Follow the car in a video from a fixed phone above the canvas. Local files only.

The four canvas corners give scale and perspective, so no ruler is needed. The car
is found as whatever is darker than the empty canvas; the canvas itself is learned
from the same video, so the phone must not move while it records.
"""
from dataclasses import dataclass

import av
import cv2
import numpy as np

PX=5  # Top-view pixels per centimeter.


def frames(path):
    """(seconds, upright BGR picture) for every frame, at most 1280 wide."""
    with av.open(str(path)) as source:
        stream=source.streams.video[0];stream.codec_context.thread_type='AUTO';first=None
        for frame in source.decode(stream):
            if frame.pts is None: continue
            t=float(frame.pts*frame.time_base);first=t if first is None else first
            picture=frame.to_ndarray(format='bgr24')
            scale=min(1.,1280/max(picture.shape[:2]))
            if scale<1: picture=cv2.resize(picture,None,fx=scale,fy=scale,interpolation=cv2.INTER_AREA)
            turn=round((getattr(frame,'rotation',0) or 0)/90)%4  # Degrees counterclockwise.
            yield t-first,np.rot90(picture,turn).copy() if turn else picture


def empty_scene(path,count=45):
    """The scene without the car: per pixel, the bright end of what was seen."""
    kept=[];step=1
    for i,(_,picture) in enumerate(frames(path)):
        if i%step==0: kept.append(picture)
        if len(kept)>=2*count: kept=kept[::2];step*=2
    if len(kept)<5: raise ValueError('The video is too short')
    return np.percentile(np.stack(kept),80,axis=0).astype(np.uint8)


def order_corners(corners,size_cm):
    """Clockwise in the picture, starting so that the first side is the long one."""
    c=np.asarray(corners,np.float32).reshape(4,2);middle=c.mean(axis=0)
    c=c[np.argsort(np.arctan2(c[:,1]-middle[1],c[:,0]-middle[0]))]
    side=np.linalg.norm(np.roll(c,-1,axis=0)-c,axis=1)
    if (side[0]+side[2]>=side[1]+side[3])!=(size_cm[0]>=size_cm[1]): c=np.roll(c,-1,axis=0)
    return c


def find_canvas(scene,size_cm=(160.,60.)):
    """Corners of the big white canvas, or None if it is not clearly four-sided."""
    gray=cv2.GaussianBlur(cv2.cvtColor(scene,cv2.COLOR_BGR2GRAY),(0,0),2);h,w=gray.shape
    level,_=cv2.threshold(gray,0,255,cv2.THRESH_BINARY+cv2.THRESH_OTSU)
    for threshold in (level,level+15,level+30,level-15):
        mask=np.uint8(gray>threshold)*255
        size=max(5,w//60)|1
        mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((size,size),np.uint8))
        mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((size,size),np.uint8))
        shapes,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        if not shapes: continue
        shape=cv2.convexHull(max(shapes,key=cv2.contourArea));area=cv2.contourArea(shape)
        if area<.08*w*h: continue
        for tolerance in np.linspace(.01,.06,11):
            quad=cv2.approxPolyDP(shape,tolerance*cv2.arcLength(shape,True),True)
            if len(quad)==4: break
        if len(quad)!=4 or not .93<area/max(1.,cv2.contourArea(quad))<1.07: continue
        q=quad.reshape(4,2)
        if ((q<=1)|(q>=(w-2,h-2))).any(): continue  # A corner is outside the picture.
        corners=order_corners(q,size_cm);side=np.linalg.norm(np.roll(corners,-1,axis=0)-corners,axis=1)
        ratio=(side[0]+side[2])/(side[1]+side[3])
        if .55<ratio/(size_cm[0]/size_cm[1])<1.6: return corners
    return None


def top_view(corners,size_cm):
    w,l=size_cm[0]*PX,size_cm[1]*PX
    return cv2.getPerspectiveTransform(np.float32(corners),np.float32([(0,0),(w,0),(w,l),(0,l)])),(round(w),round(l))


@dataclass
class Track:
    time: np.ndarray
    position: np.ndarray   # cm on the canvas; x along its long side, y down.


def follow(path,corners,size_cm=(160.,60.),scene=None):
    """Car center on the canvas in every frame where it is clearly visible."""
    matrix,size=top_view(corners,size_cm);scene=empty_scene(path) if scene is None else scene
    flat=lambda p:cv2.GaussianBlur(cv2.warpPerspective(p,matrix,size,flags=cv2.INTER_AREA),(0,0),2)
    empty=flat(scene).astype(np.int16);times,points=[],[];last=None
    for t,picture in frames(path):
        darker=(empty-flat(picture)).max(axis=2)
        mask=cv2.morphologyEx(np.uint8(darker>45)*255,cv2.MORPH_CLOSE,np.ones((2*PX+1,2*PX+1),np.uint8))
        mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,np.ones((2*PX+1,2*PX+1),np.uint8))
        count,_,stats,centers=cv2.connectedComponentsWithStats(mask)
        # The toy car covers tens of square cm; a person or a shadow covers more.
        good=[i for i in range(1,count) if 12*PX**2<stats[i,4]<260*PX**2]
        if not good: continue
        best=max(good,key=lambda i:stats[i,4]) if last is None else \
             min(good,key=lambda i:np.linalg.norm(centers[i]/PX-last))
        if last is not None and np.linalg.norm(centers[best]/PX-last)>25: continue
        last=centers[best]/PX;times.append(t);points.append(last)
    if len(times)<10: raise ValueError('The car was not found on the canvas in enough frames')
    return Track(np.array(times),np.array(points))


def speeds(track,window_s=.24):
    """Speed at every sample: straight-line fit over a short window."""
    result=np.zeros(len(track.time))
    for i,t in enumerate(track.time):
        near=np.abs(track.time-t)<=window_s/2
        if near.sum()>=3 and np.ptp(track.time[near])>.4*window_s:
            result[i]=np.linalg.norm(np.polyfit(track.time[near]-t,track.position[near],1)[0])
    return result


def runs(track,threshold=1.5,shortest_s=.25,join_s=.5):
    """Index ranges in which the car moves; short stick-slip pauses are joined."""
    moving=speeds(track)>threshold;found=[]
    for i in np.flatnonzero(moving):
        if found and track.time[i]-track.time[found[-1][1]]<=join_s: found[-1][1]=i
        else: found.append([i,i])
    return [(a,b) for a,b in found if track.time[b]-track.time[a]>=shortest_s and
            np.linalg.norm(np.ptp(track.position[a:b+1],axis=0))>1.5]


def circle(points):
    """Center, radius and RMS distance of the best circle (algebraic fit)."""
    middle=points.mean(axis=0);p=points-middle
    a=np.column_stack((2*p,np.ones(len(p))));solution=np.linalg.lstsq(a,(p**2).sum(axis=1),rcond=None)[0]
    radius=float(np.sqrt(max(0.,solution[2]+solution[:2]@solution[:2])))
    return solution[:2]+middle,radius,float(np.sqrt(np.mean((np.linalg.norm(p-solution[:2],axis=1)-radius)**2)))


def measure(track,span):
    """Distance, speeds and turning of one run."""
    a,b=span;t=track.time[a:b+1];kernel=max(1,round(.12/max(1e-3,float(np.median(np.diff(t))))))|1
    p=np.column_stack([np.convolve(np.pad(track.position[a:b+1,k],kernel//2,'edge'),np.ones(kernel)/kernel,'valid') for k in (0,1)])
    # Resample by distance so that standing still or slow parts do not dominate.
    step=np.linalg.norm(np.diff(p,axis=0),axis=1);along=np.r_[0,np.cumsum(step)]
    spread=float(np.linalg.norm(np.ptp(p,axis=0)))
    grid=np.arange(0,along[-1],.5);q=np.column_stack([np.interp(grid,along,p[:,k]) for k in (0,1)])
    v=speeds(track)[a:b+1];late=v[t>=t[0]+.4*(t[-1]-t[0])]
    result={'start_s':round(float(t[0]),2),'seconds':round(float(t[-1]-t[0]),2),'distance_cm':round(float(along[-1]),1),
            'average_cm_s':round(float(along[-1]/max(1e-6,t[-1]-t[0])),1),
            'steady_cm_s':round(float(np.median(late)),1),'peak_cm_s':round(float(np.percentile(v,95)),1),
            'direction':'unclear','radius_cm':None,'turned_deg':None,'fit_error_cm':None}
    if spread<4 or len(q)<8: return result
    center,radius,error=circle(q);r=q-center
    angle=float(np.degrees(np.unwrap(np.arctan2(r[:,1],r[:,0]))[-1]-np.unwrap(np.arctan2(r[:,1],r[:,0]))[0]))
    result['fit_error_cm']=round(error,2);result['turned_deg']=round(abs(angle))
    if radius>150 or abs(angle)<8: result['direction']='straight'
    else: result.update(direction='right' if angle>0 else 'left',radius_cm=round(radius,1))  # y points down.
    result['radius_reliable']=bool(result['radius_cm'] and abs(angle)>=25 and error<.08*radius)
    return result
