"""Fresh single-boundary support using a camera-calibrated, observed road width."""
from dataclasses import dataclass

import cv2
import numpy as np


@dataclass
class MetricInference:
    center: list
    left: list
    right: list
    inferred_left: list
    inferred_right: list
    confidence: float
    width_m: float


class MetricCorridor:
    def __init__(self,image_to_ground):
        self.matrix=np.asarray(image_to_ground,float)
        if self.matrix.shape!=(3,3) or not np.isfinite(self.matrix).all() or np.linalg.cond(self.matrix)>1e8:
            raise ValueError('Invalid metric camera calibration')
        self.inverse=np.linalg.inv(self.matrix)
        self.reset()

    def reset(self):
        self.width=self.width_time=self.support_time=None
        self.support_center=None

    def ground(self,points):
        points=np.asarray(points,float)
        homogeneous=np.c_[points,np.ones(len(points))]@self.matrix.T
        return np.divide(homogeneous[:,:2],homogeneous[:,2,None],out=np.full((len(points),2),np.nan),
                         where=np.abs(homogeneous[:,2,None])>1e-8)

    def image(self,points):
        points=np.asarray(points,float)
        homogeneous=np.c_[points,np.ones(len(points))]@self.inverse.T
        return np.divide(homogeneous[:,:2],homogeneous[:,2,None],out=np.full((len(points),2),np.nan),
                         where=np.abs(homogeneous[:,2,None])>1e-8)

    def support(self,center,now):
        self.support_center=list(center);self.support_time=now

    def observe(self,center,left,right,now):
        self.support(center,now)
        if len(center)<3 or max(len(left),len(right))<3: return
        gc=self.ground(center)
        gc=gc[np.isfinite(gc).all(axis=1)&(gc[:,0]>.03)&(gc[:,0]<1.5)]
        if len(gc)<3: return
        fit=np.polyfit(gc[:,0],gc[:,1],2)
        if min(len(left),len(right))>=3:
            l=np.array(sorted(left,key=lambda p:p[1]));r=np.array(sorted(right,key=lambda p:p[1]))
            lo,hi=max(l[0,1],r[0,1],.62),min(l[-1,1],r[-1,1],.88)
            if hi-lo<.12: return
            ys=np.linspace(lo,hi,6)
            gl=self.ground(np.column_stack((np.interp(ys,l[:,1],l[:,0]),ys)))
            gr=self.ground(np.column_stack((np.interp(ys,r[:,1],r[:,0]),ys)))
            mid=(gl+gr)/2
            widths=np.abs(gr[:,1]-gl[:,1])/np.sqrt(1+np.polyval(np.polyder(fit),mid[:,0])**2)
        else:
            # A currently measured dashed center plus one currently measured
            # boundary also observes width; no stale side is silently renewed.
            edge=self.ground(left if len(left)>=3 else right)
            edge=edge[np.isfinite(edge).all(axis=1)&(edge[:,0]>=gc[:,0].min())&(edge[:,0]<=gc[:,0].max())]
            if len(edge)<3: return
            widths=2*np.abs(edge[:,1]-np.polyval(fit,edge[:,0]))/np.sqrt(1+np.polyval(np.polyder(fit),edge[:,0])**2)
        widths=widths[np.isfinite(widths)&(widths>.04)&(widths<1.5)]
        if len(widths)<3: return
        width=float(np.median(widths))
        if np.median(np.abs(widths-width))>.20*width: return
        if self.width is not None and not .65<width/self.width<1.4: return
        self.width=width if self.width is None else .85*self.width+.15*width
        self.width_time=now

    def infer(self,contrast,edges,now):
        if (self.width is None or self.support_time is None or
                not 0<=now-self.width_time<=2.0 or not 0<=now-self.support_time<=.20):
            return None
        h,w=contrast.shape
        mask=np.uint8(np.abs(contrast)>35)*255
        mask=cv2.bitwise_or(mask,edges)
        mask[:int(.59*h)]=0
        connected=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,
                                  cv2.getStructuringElement(cv2.MORPH_RECT,(5,11)))
        count,labels,stats,_=cv2.connectedComponentsWithStats(connected,8)
        prior=np.array(sorted(self.support_center,key=lambda p:p[1]))
        candidates=[]
        for label in range(1,count):
            if stats[label,cv2.CC_STAT_HEIGHT]<.16*h or stats[label,cv2.CC_STAT_AREA]<.0005*w*h:
                continue
            for side in ('left','right'):
                observed=[]
                for yn in np.linspace(.61,.93,9):
                    y=int(yn*h)
                    xs=np.where((labels[max(0,y-2):y+3]==label).any(axis=0))[0]/w
                    cx=np.interp(yn,prior[:,1],prior[:,0])
                    gap=.035+.12*(yn-.5)
                    xs=xs[(xs<cx-gap)&(xs>cx-.55)] if side=='left' else xs[(xs>cx+gap)&(xs<cx+.55)]
                    if len(xs): observed.append((float(xs[-1] if side=='left' else xs[0]),float(yn)))
                if len(observed)<5: continue
                edge=self.ground(observed)
                edge=edge[np.isfinite(edge).all(axis=1)&(edge[:,0]>.04)&(edge[:,0]<.8)]
                if len(edge)<5 or np.ptp(edge[:,0])<.07: continue
                fit=np.polyfit(edge[:,0],edge[:,1],2)
                residual=float(np.sqrt(np.mean((np.polyval(fit,edge[:,0])-edge[:,1])**2)))
                if residual>.08*self.width: continue
                forward=np.linspace(edge[:,0].min(),edge[:,0].max(),9)
                boundary=np.column_stack((forward,np.polyval(fit,forward)))
                slope=np.polyval(np.polyder(fit),forward)
                normal=np.column_stack((-slope,np.ones(len(slope))))/np.sqrt(1+slope**2)[:,None]
                sign=1 if side=='left' else -1
                center=self.image(boundary+sign*normal*self.width/2)
                opposite=self.image(boundary+sign*normal*self.width)
                good=np.isfinite(center).all(axis=1)&(center[:,0]>.02)&(center[:,0]<.98)&(center[:,1]>.51)&(center[:,1]<.97)
                center=center[good];opposite=opposite[good]
                if len(center)<4 or np.ptp(center[:,1])<.12 or center[:,1].max()<.73: continue
                error=np.median(np.abs(center[:,0]-np.interp(center[:,1],prior[:,1],prior[:,0])))
                if error>.12: continue
                center_list=sorted([tuple(map(float,p)) for p in center],key=lambda p:p[1])
                opposite_list=sorted([tuple(map(float,p)) for p in opposite if np.isfinite(p).all()],key=lambda p:p[1])
                confidence=float(np.clip(.70-2*residual/self.width-error,.60,.70))
                result=MetricInference(center_list,observed if side=='left' else [],
                        observed if side=='right' else [],opposite_list if side=='right' else [],
                        opposite_list if side=='left' else [],confidence,self.width)
                candidates.append((len(observed)-20*error-20*residual/self.width,result))
        return max(candidates,key=lambda item:item[0])[1] if candidates else None
