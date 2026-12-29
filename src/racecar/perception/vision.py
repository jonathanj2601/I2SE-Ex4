"""Adaptive contrast and dashed-chain baseline with explicit uncertainty.

This baseline is under validation. Confidence is a heuristic score, not probability.
"""
from dataclasses import asdict, dataclass, field
import time

import cv2
import numpy as np
from .ground import GroundGeometry
from .metric import MetricCorridor
from .motion import AXLE_BEHIND_CAMERA_CM,CAMERA_HEIGHT_CM,FloorMotion,RoadMemory


@dataclass
class RoadObservation:
    frame_id: int
    state: str
    confidence: float
    polarity: str
    center: list[tuple[float, float]] = field(default_factory=list)
    left: list[tuple[float, float]] = field(default_factory=list)
    right: list[tuple[float, float]] = field(default_factory=list)
    processing_ms: float = 0
    reason: str = ""
    semantic: np.ndarray | None = field(default=None, repr=False)
    evidence: dict = field(default_factory=dict)
    inferred_left: list = field(default_factory=list)
    inferred_right: list = field(default_factory=list)


class RoadPerception:
    def __init__(self, width=640, horizon=.50, prediction_ttl=.15, acquisition_frames=3,image_to_ground=None,
                 crop_processing=True):
        cv2.setNumThreads(1)
        if width < 160 or not .2 < horizon < .8:
            raise ValueError("Invalid working resolution or road ROI")
        self.width, self.horizon, self.prediction_ttl = width, horizon, prediction_ttl
        self.crop_processing=crop_processing
        self.previous = None
        self.inked = None
        self.previous_time = None
        self.polarity = None
        self.switch_candidate = None
        self.switch_count = 0
        if acquisition_frames<1:
            raise ValueError('Acquisition confirmation count must be positive')
        self.acquisition_frames=acquisition_frames
        self.pending_center=None
        self.pending_time=None
        self.pending_count=0
        self.ground=GroundGeometry()
        self.motion=FloorMotion();self.memory=RoadMemory()
        self.metric=MetricCorridor(image_to_ground) if image_to_ground is not None else None

    def reset(self):
        self.previous = self.previous_time = self.polarity = None
        self.switch_candidate, self.switch_count = None, 0
        self.pending_center=self.pending_time=None
        self.pending_count=0
        self.ground.reset()
        self.motion.reset();self.memory.reset()
        if self.metric: self.metric.reset()

    @staticmethod
    def _corridor_supported(center,left,right):
        """Reject crossed, implausibly narrow or off-vehicle boundary pairs."""
        if len(left)<3 or len(right)<3:
            return False
        l=np.array(sorted(left,key=lambda p:p[1]))
        r=np.array(sorted(right,key=lambda p:p[1]))
        lo,hi=max(l[0,1],r[0,1]),min(l[-1,1],r[-1,1])
        if hi-lo<.12:
            return False
        levels=np.linspace(lo,hi,7)
        lx=np.interp(levels,l[:,1],l[:,0]);rx=np.interp(levels,r[:,1],r[:,0])
        widths=rx-lx
        if np.min(widths)<.045 or np.median(widths)<.10 or widths[-1]<.75*widths[0]:
            return False
        # The vehicle must be inside the selected near corridor. A chair leg or
        # neighboring lane far to one side is not a road beneath this camera.
        foot_left=np.polyval(np.polyfit(l[-3:,1],l[-3:,0],1),.95)
        foot_right=np.polyval(np.polyfit(r[-3:,1],r[-3:,0],1),.95)
        if not foot_left-.04 < .5 < foot_right+.04:
            return False
        within=[(x-np.interp(y,l[:,1],l[:,0]))/
                max(.01,np.interp(y,r[:,1],r[:,0])-np.interp(y,l[:,1],l[:,0]))
                for x,y in center if lo<=y<=hi]
        return len(within)>=3 and sum(.12<v<.88 for v in within)>=.8*len(within)

    @staticmethod
    def _lane_position(point,left,right):
        """Position across the locally observed lane: 0 left edge, 1 right edge.

        The width comes from this frame's own boundaries at the point's row, so a
        hand-drawn lane may widen or narrow. None means it was not observable.
        """
        if len(left)<3 or len(right)<3: return None
        x,y=point;edges=[]
        for side in (left,right):
            near=np.array(sorted(side,key=lambda p:p[1])[-4:])
            # Interpolate in view; extrapolate the nearest tangent when the edge
            # has already left the side of the image above this row.
            edges.append(float(np.interp(y,near[:,1],near[:,0]) if near[0,1]<=y<=near[-1,1]
                               else np.polyval(np.polyfit(near[:,1],near[:,0],1),y)))
        width=edges[1]-edges[0]
        return (x-edges[0])/width if width>.10 else None

    @staticmethod
    def _long_straight_chain(center):
        """Five or more dashes in one straight line from the car: enough to start
        on a decorated mat, whose printed arrows hide the true lane edges."""
        if len(center)<5: return False
        p=np.asarray(center);fit=np.polyfit(p[:,1],p[:,0],1)
        return bool(p[:,1].max()>=.78 and np.ptp(p[:,1])>=.25 and
                    np.max(np.abs(np.polyval(fit,p[:,1])-p[:,0]))<.015)

    def _dash_sized(self,labels,stat,label,h,w):
        """A dash across the view looks long and flat; on the floor it is short."""
        x,y,bw,bh,_=stat
        part=labels[y:y+bh,x:x+bw]==label
        ends=[(x+c,y+np.flatnonzero(part[:,c]).mean()) for c in (0,bw-1)]
        floor=self.ground.floor(np.array(ends)/(w,h),h/w)
        return bool(np.linalg.norm(floor[1]-floor[0])<=1.3*self.ground.half_width)

    def _dash_shapes(self,dashes,floor,labels,stats):
        """Describe a long dash by its two ends as well as its middle.

        Hand-drawn dashes can be so long that a bend shows only two of them. Their
        ends are measured ink and carry the direction that the centers lose.
        """
        h,w=labels.shape;out=[]
        for i,dash in enumerate(dashes):
            x,y,bw,bh,_=stats[dash[3]]
            ys,xs=np.nonzero(labels[y:y+bh,x:x+bw]==dash[3]);pixels=np.column_stack((xs+x,ys+y)).astype(float)
            ground=self.ground.floor(pixels/(w,h),h/w)
            heading=floor[min(i+1,len(floor)-1)]-floor[max(i-1,0)]
            along=(ground-floor[i])@(heading/max(1e-6,np.linalg.norm(heading)))
            low,high=np.percentile(along,[4,96])
            ends=[dash]
            if high-low>=.4*self.ground.half_width:
                near,far=pixels[along<=low].mean(axis=0),pixels[along>=high].mean(axis=0)
                ends=[(*near,*dash[2:]),dash,(*far,*dash[2:])]
            # Rows must keep decreasing: later stages interpolate over them.
            out += [p for p in ends if p is dash or abs(p[1]-dash[1])>=2]
        kept=[]
        for p in out:
            if kept and p[1]>kept[-1][1]-1:
                if any(p is d for d in dashes): kept.pop()
                else: continue
            kept.append(p)
        return kept

    def _floor_edge(self,road,labels,stats,centers,strength,ink,used,sign):
        """Look for a missing lane edge by its place on the floor, not by image rows."""
        h,w=labels.shape;best=[]
        for label in range(1,len(stats)):
            x,y,bw,bh,area=stats[label]
            if area<60 or label in used: continue
            ys,xs=np.nonzero(labels[y:y+bh,x:x+bw]==label)
            if strength[ys+y,xs+x].mean()<ink*np.interp(centers[label][1]/h,[.62,.74,.80],[.20,.45,.65]): continue
            pick=np.linspace(0,len(xs)-1,min(200,len(xs))).astype(int)
            edge=self.ground.solid_edge(road,np.column_stack(((xs[pick]+x)/w,(ys[pick]+y)/h)),h/w,sign)
            if len(edge)>len(best): best=edge
        return best

    @staticmethod
    def _ink_contrast(strength,labels,stats,centers):
        """Typical contrast of the strongest near markings; 0 when there are none."""
        h=strength.shape[0];found=[]
        for label in range(1,len(stats)):
            x,y,bw,bh,area=stats[label]
            if area<40 or centers[label][1]<.68*h: continue
            part=labels[y:y+bh,x:x+bw]==label
            found.append(float(strength[y:y+bh,x:x+bw][part].mean()))
        return float(np.median(sorted(found)[-3:])) if found else 0.

    def _infer_between_boundaries(self,contrast,prior,y0):
        h,w=contrast.shape
        if prior is None or not prior.center: return [],[],[]
        evidence=np.uint8(np.abs(contrast)>35)*255
        evidence[:y0]=0
        if self.ground.ready and self.inked is not None: evidence[~self.inked]=0
        evidence=cv2.morphologyEx(evidence,cv2.MORPH_CLOSE,
                                cv2.getStructuringElement(cv2.MORPH_RECT,(5,11)))
        count,labels,stats,_=cv2.connectedComponentsWithStats(evidence,8)
        ids=[i for i in range(1,count) if stats[i,cv2.CC_STAT_HEIGHT]>.22*h]
        solid=np.isin(labels,ids)
        points=sorted(prior.center,key=lambda p:p[1])
        left,right,center=[],[],[]
        for yn in np.linspace(.60,.90,7):
            yy=int(yn*h)
            cx=float(np.interp(yn,[p[1] for p in points],[p[0] for p in points]))*w
            xs=np.where(solid[max(0,yy-2):yy+3].any(axis=0))[0]
            l=xs[(xs<cx-.07*w)&(xs>cx-.45*w)]
            r=xs[(xs>cx+.07*w)&(xs<cx+.45*w)]
            if not len(l) or not len(r): continue
            lx,rx=float(l[-1])/w,float(r[0])/w
            middle=(lx+rx)/2
            if abs(middle-cx/w)>.12: continue
            left.append((lx,float(yn)));right.append((rx,float(yn)));center.append((middle,float(yn)))
        if (len(center)<4 or center[-1][1]-center[0][1]<.15 or
                not self._corridor_supported(center,left,right)): return [],[],[]
        return center,left,right

    def _hypothesis(self, contrast, sign, y0, previous, edges=None):
        failures=[];self.candidates=[]
        h, w = contrast.shape
        horizon=self.ground.horizon
        strength = contrast * sign
        threshold = max(14., float(np.percentile(np.abs(contrast[y0:]), 87)) * .95)
        mask = np.uint8(strength > threshold) * 255
        mask[:y0] = 0
        # Nothing at or above the learned horizon can lie on the track surface.
        if horizon is not None: mask[:max(y0,round((horizon+.012)*h))]=0
        mask[int(.98*h):] = 0
        count, labels, stats, centers = cv2.connectedComponentsWithStats(mask, 8)
        candidates, boundary_labels, component_contrast, component_axes = [], [], {}, {}
        component_sizes={};cut_short={}
        ink=self._ink_contrast(strength,labels,stats,centers)
        for label in range(1, count):
            x, y, bw, bh, area = stats[label]
            cx, cy = centers[label]
            near_dash=(cy>.70*h and abs(cx-.5*w)<.20*w and bw<.10*w and bh<.40*h)
            if near_dash and self.ground.ready and self.ground.length(y/h,(y+bh)/h,h/w)>2.5:
                # A solid lane edge under the car is far longer than any dash.
                near_dash=False
            if (bh > .20*h or (area > .012*w*h and bh > .10*h)) and not near_dash:
                boundary_labels.append(label)
                continue
            if area < 4 or bh < 2: continue
            flat=area > .012*w*h or bw > .22*w or bw > 9*bh
            if flat and not (self.ground.ready and self._dash_sized(labels,stats[label],label,h,w)):
                continue
            # A component cut by the top of the road ROI is not an isolated
            # dash. Real low-mounted footage otherwise links the visible center
            # dashes to a clipped background/leg edge above the road horizon.
            if y<=y0:
                continue
            if cy < y0+3:
                continue
            patch = strength[y:y+bh, x:x+bw]
            component = labels[y:y+bh, x:x+bw] == label
            mean_contrast=float(patch[component].mean())
            component_contrast[label]=mean_contrast
            # Pencil guides and smudges are far fainter than the ink in the same
            # picture. Blur legitimately weakens distant ink, so ask less there.
            if mean_contrast<ink*np.interp(cy/h,[.62,.74],[.20,.45]): continue
            quality = min(2., mean_contrast / 75) + min(1., area / 80)
            if previous is None and mean_contrast<30:
                continue
            # Anti-aliased subpixel flecks must not become a near-field anchor
            # ahead of a real dash and invalidate the entire selected chain.
            if previous is not None and quality < 1.0:
                continue
            component_axes[label]=(0.,1.,0.)
            component_sizes[label]=(float(area),float(bw))
            # The bottom ROI cuts a real near dash short: its truncated PCA
            # can become horizontal although the full marking runs forward.
            clipped_near=y+bh>=int(.98*h)
            cut_short[label]=clipped_near
            if cy>.78*h and not clipped_near:
                moments=cv2.moments(np.uint8(component),binaryImage=True)
                a,b,c=moments['mu20'],moments['mu02'],moments['mu11']
                if horizon is not None:
                    # Compare directions on the floor: perspective flattens a
                    # forward dash until it looks square or even transverse.
                    stretch=self.ground.forward_stretch(cy/h,h/w)
                    b,c=b*stretch**2,c*stretch
                anisotropy=np.hypot(a-b,2*c)/max(1e-9,a+b)
                angle=.5*np.arctan2(2*c,a-b)
                component_axes[label]=(np.cos(angle),np.sin(angle),anisotropy)
            candidates.append((float(cx), float(cy), quality, label))
        candidates = sorted(sorted(candidates, key=lambda p:p[2], reverse=True)[:100], key=lambda p:-p[1])
        if not candidates:
            return 0., [], [], [], mask, labels, [], ['no-marking-candidates']
        self.candidates=[(p[0]/w,p[1]/h) for p in candidates]
        values=np.asarray(candidates)
        xs,ys=values[:,0],values[:,1]
        axes=np.array([component_axes[p[3]] for p in candidates])
        areas,widths=np.array([component_sizes[p[3]] for p in candidates]).T
        cut=np.array([cut_short[p[3]] for p in candidates])
        anchors=np.full(len(candidates),.5*w)
        if previous and previous.center:
            old=sorted(previous.center,key=lambda p:p[1])
            anchors=np.interp(ys/h,[p[1] for p in old],[p[0] for p in old])*w
        scores=np.full(len(candidates),-np.inf)
        parents=np.full(len(candidates),-1,dtype=int)
        slopes=np.zeros(len(candidates));lengths=np.ones(len(candidates),dtype=int)
        gaps=np.full(len(candidates),.25*h)
        floor=self.ground.floor(np.column_stack((xs/w,ys/h)),h/w) if self.ground.ready else None
        floor_gaps=np.zeros(len(candidates));headings=np.zeros((len(candidates),2))
        # Vectorize all predecessor edges for a node; preserve the acyclic
        # near-to-far association without thousands of Python inner-loop calls.
        for i,(x,y,q,label) in enumerate(candidates):
            base=q-4*abs(x-anchors[i])/w if y>.67*h else -10
            if y>.78*h and abs(axes[i,1])<.5: base-=2
            scores[i]=base
            if not i: continue
            dy,dx=ys[:i]-y,x-xs[:i]
            allowed=(dy>=5)&(dy<=.25*h)&(np.abs(dx)<=.16*w+.9*dy)
            # On a ground plane, distant dashes get smaller and closer, even
            # allowing handmade variation and missed marks. Do not extend a
            # dense real chain into larger room/furniture blobs across a gap.
            allowed &= (areas[i]<=np.maximum(40.,2.5*areas[:i]))
            allowed &= (widths[i]<=np.maximum(8.,1.8*widths[:i]))
            if floor is None:
                allowed &= (lengths[:i]<2)|(dy<=np.maximum(.08*h,2.5*gaps[:i]))
            else:
                # In a curve distant dashes lie almost side by side in the image.
                # Judge spacing and turning where they are regular: on the floor.
                step=floor[i]-floor[:i];length=np.maximum(1e-6,np.linalg.norm(step,axis=1))
                turn=(step*headings[:i]).sum(axis=1)/length
                # Only the visible rest of a dash cut by the picture edge is small.
                allowed=((dy>=2)&(length<=2.2*self.ground.half_width)&
                         (cut[:i]|(areas[i]<=np.maximum(40.,2.5*areas[:i])))&
                         ((lengths[:i]<2)|((length<=2.2*floor_gaps[:i])&(turn>.60))))
            safe_dy=np.maximum(dy,5)
            transition=scores[:i]+q+dy/h*5-np.abs(dx)/w*2
            distance=np.maximum(1,np.hypot(dx,dy))
            agreement=np.minimum(np.abs(axes[i,0]*dx-axes[i,1]*dy),
                                 np.abs(axes[:i,0]*dx-axes[:i,1]*dy))/distance
            transition+=np.where((y>.78*h)&(ys[:i]>.78*h),np.where(agreement>.65,.4,-1.8),0)
            transition-=np.where(lengths[:i]>1,np.minimum(3,np.abs(dx/safe_dy-slopes[:i]))*.55,0)
            transition=np.where(allowed,transition,-np.inf)
            parent=int(np.argmax(transition))
            if transition[parent]>base:
                scores[i]=transition[parent];parents[i]=parent
                lengths[i]=lengths[parent]+1;slopes[i]=dx[parent]/safe_dy[parent]
                gaps[i]=dy[parent]
                if floor is not None:
                    floor_gaps[i]=max(length[parent],floor_gaps[parent]);headings[i]=step[parent]/length[parent]
        chain=[];node=int(np.argmax(scores))
        while node>=0:
            chain.append(node);node=parents[node]
        chain.reverse()
        dashes = [candidates[i] for i in chain]
        points = dashes
        if floor is not None and len(dashes)>=2:
            points=self._dash_shapes(dashes,floor[chain],labels,stats)
        span = (points[0][1]-points[-1][1])/h
        extent,too_short=span/.30,span<.14
        if floor is not None:
            # A bend compresses rows, so measure the visible path on the floor.
            path=self.ground.floor([(p[0]/w,p[1]/h) for p in points],h/w)
            travelled=float(np.linalg.norm(np.diff(path,axis=0),axis=1).sum())/self.ground.half_width
            extent,too_short=travelled/2,travelled<.8
        score = float(np.clip(.35*min(1,len(points)/5)+.45*min(1,extent)+.20*min(1,np.mean([p[2] for p in points])/2),0,1))
        if previous is None and (component_contrast[points[0][3]]<35 or
                                 np.median([component_contrast[p[3]] for p in points])<30):
            score *= .25
            failures.append('weak-marking-contrast')
        if len(points)<3 or too_short or points[0][1]<.70*h or points[0][2]<1.0:
            score *= .25
            failures.append('weak-dashed-chain')
        left, right = [], []
        boundary_mask = np.isin(labels, boundary_labels)
        # Curb colors and gaps may split contrast components. Reconstruct only
        # boundary evidence, independently of the dashed-center components.
        boundary_input = mask.copy()
        if edges is not None:
            boundary_input = cv2.bitwise_or(boundary_input, edges)
        boundary_input[:y0] = 0
        connected = cv2.morphologyEx(boundary_input, cv2.MORPH_CLOSE,
                                     cv2.getStructuringElement(cv2.MORPH_RECT,(7,15)))
        bn, bl, bs, _ = cv2.connectedComponentsWithStats(connected,8)
        long_ids = [i for i in range(1,bn) if bs[i,cv2.CC_STAT_HEIGHT]>.18*h
                    and bs[i,cv2.CC_STAT_AREA]>.0005*w*h]
        boundary_mask |= np.isin(bl,long_ids)
        # Outlines of pencil lines are as long as those of a lane edge, but never as dark.
        rows=np.arange(h,dtype=np.float32)[:,None]/h
        self.inked=cv2.dilate(strength,np.ones((5,9),np.uint8))>=ink*np.interp(rows,[.62,.74,.80],[.20,.45,.65])
        boundary_mask &= self.inked
        center_sorted = sorted(points, key=lambda p:p[1])
        for yy in np.linspace(max(y0+5,points[-1][1]), points[0][1], 7):
            xx = np.interp(yy,[p[1] for p in center_sorted],[p[0] for p in center_sorted])
            xs = np.where(boundary_mask[max(0,int(yy)-2):int(yy)+3].any(axis=0))[0]
            clearance=(.025+.12*max(0,yy/h-.5))*w
            lx, rx = xs[xs<xx-clearance], xs[xs>xx+clearance]
            if len(lx): left.append((float(lx[-1])/w,float(yy)/h))
            if len(rx): right.append((float(rx[0])/w,float(yy)/h))
        # The nearest dash must lie in the middle of the lane, wherever the lane
        # is in the image: a car right of center or a curve moves both together.
        # Only without two boundaries is the image center the available proxy.
        position=self._lane_position((points[0][0]/w,points[0][1]/h),left,right)
        if (not (self.ground.ready and len(points)>=3) and
                (abs(points[0][0]/w-.5)>.23 if position is None else not .20<position<.80)):
            score *= .25
            failures.append('dash-outside-lane')
        # A chain of floor texture is not sufficient evidence of a road. Require
        # corroborating boundaries on both sides before this baseline reports it.
        enough_quality = np.median([p[2] for p in points]) >= 1.1
        # A turn may put one boundary outside the image. Accept a currently
        # measured dash chain only when a recently acquired track and the other
        # boundary corroborate it. This cannot bootstrap from a single edge.
        partial_supported = False
        if previous and previous.center and enough_quality and len(points)>=3 and span>=.14:
            prior_points = sorted(previous.center,key=lambda p:p[1])
            disagreement = [abs(p[0]/w-np.interp(p[1]/h,
                            [v[1] for v in prior_points],[v[0] for v in prior_points])) for p in points]
            partial_supported = (max(len(left),len(right))>=4 and
                                 float(np.median(disagreement))<.075 and
                                 max(disagreement)<.15)
        lane_failure=None
        # Clear dashes exactly where the road measured a moment ago must be now.
        on_road=(self.ground.ready and enough_quality and not failures and
                 self.memory.offset(self._on_floor([(p[0]/w,p[1]/h) for p in points],h),trail=True) is not None)
        if self.ground.ready and len(points)>=3:
            road=[(p[0]/w,p[1]/h) for p in points]
            left,right,lane_failure=self.ground.check(road,left,right,h/w)
            if lane_failure in {'missing-boundaries','visible-boundary-missing'}:
                used={p[3] for p in dashes}
                sides=[side if len(side)>=4 else
                       self._floor_edge(road,labels,stats,centers,strength,ink,used,sign_) or side
                       for side,sign_ in ((left,-1),(right,1))]
                if sides!=[left,right]: left,right,lane_failure=self.ground.check(road,*sides,h/w)
            if on_road and lane_failure and lane_failure!='vehicle-outside-lane':
                # Odd or missing edges do not outweigh the dashes themselves. Three of
                # them, or two and an even edge, are enough while the car is inside.
                sides=self.ground.regular_edges(road,left,right,h/w)
                if any(sides) or len(dashes)>=3: (left,right),lane_failure=sides,'';score=min(score,.68)
        if lane_failure is not None:
            if lane_failure or not enough_quality:
                score *= .25
                failures.append(lane_failure or 'marking-quality')
            elif min(len(left),len(right))<3: score=min(score,.68)
        elif (len(left)<3 or len(right)<3) and partial_supported:
            score = min(score,.68)
        elif len(left)<3 or len(right)<3 or not enough_quality:
            score *= .35
            failures.append('missing-boundaries-or-marking-quality')
        else:
            ly,lx=zip(*[(y,x) for x,y in left])
            ry,rx=zip(*[(y,x) for x,y in right])
            bracketed=sum(np.interp(p[1]/h,ly,lx)<p[0]/w<np.interp(p[1]/h,ry,rx) for p in points)
            if bracketed < .8*len(points):
                score *= .35
                failures.append('center-not-bracketed')
            if not self._corridor_supported([(p[0]/w,p[1]/h) for p in points],left,right):
                score *= .25
                failures.append('implausible-corridor')
        if previous and previous.center:
            old=sorted(previous.center,key=lambda p:p[1])
            overlapping=[p for p in points if old[0][1] <= p[1]/h <= old[-1][1]]
            if self.ground.ready:
                if not on_road and len(points)>=2 and self.ground.path_shift([(p[0]/w,p[1]/h) for p in points],old,h/w)>.45:
                    score *= .35
                    failures.append('temporal-discontinuity')
            elif len(overlapping)>=3:
                error=[abs(p[0]/w-np.interp(p[1]/h,[v[1] for v in old],
                                          [v[0] for v in old])) for p in overlapping]
                if float(np.median(error))>.10:
                    score *= .35
                    failures.append('temporal-discontinuity')
        if score>=.5:
            aligned=[]
            for i,point in enumerate(dashes):
                if point[1]<.78*h: continue
                label=point[3]
                ax,ay,anisotropy=component_axes[label]
                before,after=dashes[max(0,i-1)],dashes[min(len(dashes)-1,i+1)]
                tangent=np.array([after[0]-before[0],after[1]-before[1]])
                if horizon is not None: tangent[1]*=self.ground.forward_stretch(point[1]/h,h/w)
                agreement=abs(float(tangent@np.array([ax,ay])))/max(1,np.linalg.norm(tangent))
                # A square/foreshortened dash has no reliable principal axis.
                # The owner's real near dash has anisotropy ~.28 while its
                # chain and both continuous boundaries agree. Treat its PCA as
                # uninformative, rather than as evidence against the road.
                # Strongly elongated transverse components still contradict it.
                aligned.append(None if anisotropy<=.35 else agreement>.80)
            # Road dashes follow the local path tangent. Horizontal furniture
            # reflections and repeated transverse decorations cannot form a
            # centerline merely by lying inside a plausible polygon.
            # Perspective foreshortens distant longitudinal dashes until they
            # appear horizontal. Image-axis tests are meaningful only nearby.
            informative=[value for value in aligned if value is not None]
            ambiguous_supported=(lane_failure=='' or aligned and not informative and len(points)>=4 and span>=.20
                                 and enough_quality and
                                 self._corridor_supported([(p[0]/w,p[1]/h) for p in points],left,right))
            if not on_road and ((not aligned and previous is None and lane_failure!='') or
                    informative and (not informative[0] or sum(informative)<.5*len(informative)) or
                    aligned and not informative and not ambiguous_supported):
                score *= .25
                failures.append('marking-orientation')
        return score, points, left, right, mask, labels, [p[3] for p in points], failures

    def _on_floor(self,points,h):
        """Centimeters from the rear axle, near to far."""
        floor=self.ground.floor(points,h/self.width)*CAMERA_HEIGHT_CM
        floor[:,1]+=AXLE_BEHIND_CAMERA_CM
        return floor[np.argsort(floor[:,1])] if len(points)<2 or points[0][1]>=points[-1][1] else floor[::-1]

    def process(self, image, frame_id=0, timestamp_s=None):
        started = time.perf_counter()
        now = time.monotonic() if timestamp_s is None else timestamp_s
        if (image is None or image.ndim != 3 or image.shape[2] != 3 or
                image.dtype!=np.uint8 or min(image.shape[:2])<8):
            raise ValueError("Expected a BGR image")
        if not np.isfinite(now):
            raise ValueError('Frame timestamp must be finite')
        h = round(image.shape[0]*self.width/image.shape[1])
        frame = cv2.resize(image,(self.width,h),interpolation=cv2.INTER_AREA)
        y0 = int(self.horizon*h)
        # Keep enough context for the largest Gaussian kernel; retain the
        # original image coordinates and the entire permitted lookahead ROI.
        top=max(0,y0-40) if self.crop_processing else 0
        gray = cv2.cvtColor(frame[top:],cv2.COLOR_BGR2GRAY)
        moved=self.motion.update(gray,top,now);self.memory.advance(moved)
        smooth = cv2.GaussianBlur(gray,(3,3),0).astype(np.float32)
        near_weight=np.clip((np.arange(top,h,dtype=np.float32)/h-.55)/.35,0,1)[:,None]
        small=cv2.GaussianBlur(smooth,(0,0),5)
        large=cv2.GaussianBlur(smooth,(0,0),12)
        contrast_roi = smooth-(small*(1-near_weight)+large*near_weight)
        edges_roi = cv2.Canny(smooth.astype(np.uint8),65,160)
        if top:
            contrast=np.zeros((h,self.width),np.float32);contrast[top:]=contrast_roi
            edges=np.zeros((h,self.width),np.uint8);edges[top:]=edges_roi
        else:
            contrast,edges=contrast_roi,edges_roi
        blur = float(cv2.Laplacian(gray[y0-top:],cv2.CV_32F).var())
        prior=self.previous if self.previous_time is not None and 0<=now-self.previous_time<=self.prediction_ttl else None
        # One track does not swap ink colors mid-run. Bright halos beside dark ink
        # must not replace the real line after the car has left its lane.
        locked=self.polarity if self.ground.ready else None
        hypotheses = {name:self._hypothesis(contrast,sign,y0,prior,edges)
                      for name,sign in [("light-markings",1),("dark-markings",-1)]
                      if locked in (None,name)}
        chosen = max(hypotheses,key=lambda k:hypotheses[k][0])
        if self.polarity and chosen != self.polarity and hypotheses[self.polarity][0] >= .70*hypotheses[chosen][0]:
            chosen = self.polarity
        score, points, left, right, mask, labels, selected,failures = hypotheses[chosen]
        # Acquisition needs strong near-field evidence, not a few distant room
        # edges. Tracking may use weaker evidence only after this gate succeeds.
        # Once the ground geometry is known, the lane check on the floor already
        # establishes that this is the road under the car, also inside a curve.
        if prior is None and points and not self.ground.ready:
            span=(points[0][1]-points[-1][1])/h
            if points[0][1]<.78*h or span<.20 or len(points)<4:
                score *= .35
                failures.append('cold-start-near-field')
        if not self.ground.ready and points and score>=.58:
            center=[(p[0]/self.width,p[1]/h) for p in points]
            horizon,spread=self.ground.find_horizon(center,left,right,h/self.width)
            if spread<.25:
                keep=[p[1]>horizon+.02 for p in center]
                points=[p for p,ok in zip(points,keep) if ok];selected=[p[3] for p in points]
                left,right=[[p for p in side if p[1]>horizon+.02] for side in (left,right)]
            elif prior is None and not self._long_straight_chain(center):
                score *= .35
                failures.append('no-consistent-ground-plane')
        semantic = np.full_like(frame,(30,30,30))
        center = [(p[0]/self.width,p[1]/h) for p in points]
        valid = score>=.58 and blur>=12
        state, reason, road = "measured", "", None
        inferred_left=[];inferred_right=[];metric_result=None
        acquiring=False
        if valid and prior is None:
            ordered=sorted(center,key=lambda p:p[1])
            signature=np.interp([.62,.75,.90],[p[1] for p in ordered],[p[0] for p in ordered])
            consistent=(self.pending_time is not None and 0<now-self.pending_time<=.15 and
                        (self.ground.path_shift(center,self.pending_path,h/self.width)<.25 if self.ground.ready
                         else np.max(np.abs(signature-self.pending_center))<.06))
            self.pending_path=ordered
            self.pending_count=self.pending_count+1 if consistent else 1
            self.pending_center,self.pending_time=signature,now
            # A road that continues the remembered one is already confirmed.
            known=self.ground.ready and self.memory.offset(self._on_floor(center,h)) is not None
            acquiring=self.pending_count<self.acquisition_frames and not known
            if acquiring: valid=False
        elif not valid:
            self.pending_center=self.pending_time=None
            self.pending_count=0
        if not valid:
            seen_edges=(left,right)
            state, reason, center, left, right = "unknown", '|'.join(failures) or "insufficient-geometric-evidence", [], [], []
            score = min(score,.4)
            if acquiring:
                reason='confirming-temporal-track-evidence'
            if blur < 12:
                reason = "low-image-detail"
            inference_prior=self.previous if self.previous_time is not None and 0<=now-self.previous_time<=.5 else None
            inferred,il,ir=self._infer_between_boundaries(contrast,inference_prior,y0) if blur>=12 else ([],[],[])
            if inferred and self.ground.ready:
                # Row midpoints are wrong when a bend shifts one edge sideways.
                il_ok,ir_ok,failure=self.ground.check(inferred,il,ir,h/self.width)
                if failure or min(len(il_ok),len(ir_ok))<3: inferred=[]
            dashes=[(p[0]/self.width,p[1]/h) for p in points]
            offset=(self.memory.offset(self._on_floor(dashes,h),[self._on_floor(e,h) for e in seen_edges if e])
                    if self.ground.ready and blur>=12 and dashes else None)
            if offset is None and self.ground.ready and blur>=12 and self.memory.path is not None:
                # The longest chain may be another part of the track: look for the
                # dashes of the remembered road itself.
                near=self.memory.nearby(self._on_floor(self.candidates,h)) if self.candidates else []
                if len(near):
                    dashes=[self.candidates[i] for i in near]
                    offset=self.memory.offset(self._on_floor(dashes,h),[self._on_floor(e,h) for e in seen_edges if e])
            if offset is not None and not inferred:
                # Short of a full lane check, but fresh ink lies on the known road.
                state,center,score='inferred',dashes,.62;reason='dashes-on-remembered-road'
                road=self.memory.continued()+(offset,0.);self.memory.extend(self._on_floor(dashes,h))
            elif inferred:
                state,center,left,right="inferred",inferred,il,ir
                score=.60+.16*min(1,(len(inferred)-4)/3)
                reason="fresh-boundaries-center-inferred"
            elif self.metric and blur>=12 and (metric_result:=self.metric.infer(contrast,edges,now)) is not None:
                state,center,left,right='inferred',metric_result.center,metric_result.left,metric_result.right
                inferred_left,inferred_right=metric_result.inferred_left,metric_result.inferred_right
                score=metric_result.confidence
                reason='fresh-single-boundary-and-observed-metric-width'
            elif self.previous and self.previous_time is not None and 0 <= now-self.previous_time <= self.prediction_ttl and blur>=12:
                state, center = "predicted", list(self.previous.center)
                score = min(.45,self.previous.confidence*.65)
        else:
            self.polarity = chosen
        effective_left=left or inferred_left;effective_right=right or inferred_right
        if state in {"measured","inferred"} and effective_left and effective_right:
            polygon = np.array([(int(x*self.width),int(y*h)) for x,y in effective_left+list(reversed(effective_right))],np.int32)
            cv2.fillPoly(semantic,[polygon],(120,105,30))
        if state in {"measured","inferred"}:
            if valid: semantic[np.isin(labels,selected)] = (40,220,255)
            for boundary in (left,right):
                if len(boundary)>1:
                    cv2.polylines(semantic,[np.array([(int(x*self.width),int(y*h)) for x,y in boundary],np.int32)],False,(225,85,220),2)
            for boundary in (inferred_left,inferred_right):
                for i in range(len(boundary)-1):
                    if i%2==0:
                        cv2.line(semantic,(round(boundary[i][0]*self.width),round(boundary[i][1]*h)),
                                 (round(boundary[i+1][0]*self.width),round(boundary[i+1][1]*h)),(0,150,255),2)
        for x,y in center:
            point_color={"predicted":(210,240,75),"inferred":(0,150,255)}.get(state,(40,220,255))
            cv2.circle(semantic,(int(x*self.width),int(y*h)),3,point_color,-1)
        result = RoadObservation(frame_id,state,score,chosen,center,left,right,
                                 (time.perf_counter()-started)*1000,reason,semantic,
                                 {'failed_checks':failures,'contrast_scores':{k:v[0] for k,v in hypotheses.items()},
                                  'observed_road_width_m':self.metric.width if self.metric else None,
                                  'motion':asdict(moved) if moved else None,
                                  'remembered_road':road.tolist() if road is not None else None,
                                  'half_lane_cm':self.ground.half_width*CAMERA_HEIGHT_CM if self.ground.ready else None,
                                  'horizon':self.ground.horizon},
                                 inferred_left,inferred_right)
        if valid:
            self.previous, self.previous_time = result, now
            self.ground.observe(center,left,right,h/self.width)
            if self.ground.ready: self.memory.remember(self._on_floor(center,h),self.ground.half_width*CAMERA_HEIGHT_CM,
                                                       [self._on_floor(e,h) if e else [] for e in (left,right)])
            if self.metric: self.metric.observe(center,left,right,now)
        elif state=='inferred' and self.metric:
            self.metric.support(center,now)
        return result
