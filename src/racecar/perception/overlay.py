"""Annotations are derived from observations, never from simulator ground truth."""
import cv2
import numpy as np


def semantic_view(observation,plan):
    if observation.semantic is None: return None
    image=observation.semantic.copy();h,w=image.shape[:2]
    trajectory=plan.trajectory or (((.5,.99),plan.target) if plan.target is not None else ())
    if len(trajectory)>1:
        points=np.array([(round(x*w),round(y*h)) for x,y in trajectory],np.int32)
        cv2.polylines(image,[points],False,(220,230,50),2,cv2.LINE_AA)
    return image


def annotate(image, observation, plan, *, time_s=0., frame_id=0):
    result=image.copy()
    h,w=result.shape[:2]
    def points(values):
        return np.array([(round(x*w),round(y*h)) for x,y in values],dtype=np.int32)
    for boundary in (observation.left,observation.right):
        if len(boundary)>1:
            cv2.polylines(result,[points(boundary)],False,(220,70,220),max(1,w//500))
    for boundary in (observation.inferred_left,observation.inferred_right):
        for i in range(len(boundary)-1):
            if i%2==0:
                segment=points(boundary[i:i+2])
                cv2.line(result,tuple(segment[0]),tuple(segment[1]),(0,150,255),max(1,w//500))
    color={"measured":(0,230,255),"inferred":(0,150,255)}.get(observation.state,(230,220,80))
    for x,y in observation.center:
        cv2.circle(result,(round(x*w),round(y*h)),max(2,w//250),color,-1)
    if len(observation.center)>1:
        path=points(observation.center)
        for i in range(len(path)-1):
            if observation.state!="predicted" or i%2==0:
                cv2.line(result,tuple(path[i]),tuple(path[i+1]),color,max(1,w//600))
    if plan.target is not None:
        x,y=plan.target
        cv2.line(result,(w//2,h-1),(round(x*w),round(y*h)),(220,230,50),max(1,w//500))
        cv2.circle(result,(round(x*w),round(y*h)),max(4,w//150),(220,230,50),2)
    if len(plan.trajectory)>1:
        cv2.polylines(result,[points(plan.trajectory)],False,(220,230,50),max(2,w//400),cv2.LINE_AA)
    wheel=50+50*plan.command.steering
    lines=[f"Frame {frame_id} | {time_s:.3f}s | {observation.state}",
           f"Wheel {wheel:.1f}% | Speed request {100*plan.command.throttle:.1f}%",
           f"Confidence {observation.confidence:.2f} | {plan.method}"]
    scale=max(.4,w/1200)
    for i,line in enumerate(lines):
        y=round((24+i*24)*max(1,w/1000))
        cv2.putText(result,line,(10,y),cv2.FONT_HERSHEY_SIMPLEX,scale,(0,0,0),3,cv2.LINE_AA)
        cv2.putText(result,line,(10,y),cv2.FONT_HERSHEY_SIMPLEX,scale,(255,255,255),1,cv2.LINE_AA)
    return result
