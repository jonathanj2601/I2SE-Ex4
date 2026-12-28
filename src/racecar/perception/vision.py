"""Adaptive contrast and dashed-chain baseline with explicit uncertainty.

This baseline is under validation. Confidence is a heuristic score, not probability.
"""
from dataclasses import dataclass, field
import time

import cv2
import numpy as np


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


class RoadPerception:
    def __init__(self, width=640, horizon=.50, prediction_ttl=.15):
        cv2.setNumThreads(1)
        if width < 160 or not .2 < horizon < .8:
            raise ValueError("Invalid working resolution or road ROI")
        self.width, self.horizon, self.prediction_ttl = width, horizon, prediction_ttl
        self.previous = None
        self.previous_time = None
        self.polarity = None
        self.switch_candidate = None
        self.switch_count = 0

    def reset(self):
        self.previous = self.previous_time = self.polarity = None
        self.switch_candidate, self.switch_count = None, 0

    def _infer_between_boundaries(self,contrast,prior,y0):
        h,w=contrast.shape
        if prior is None or not prior.center: return [],[],[]
        evidence=np.uint8(np.abs(contrast)>35)*255
        evidence[:y0]=0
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
        if len(center)<4 or center[-1][1]-center[0][1]<.15: return [],[],[]
        return center,left,right

    def _hypothesis(self, contrast, sign, y0, previous, edges=None):
        h, w = contrast.shape
        strength = contrast * sign
        threshold = max(14., float(np.percentile(np.abs(contrast[y0:]), 87)) * .95)
        mask = np.uint8(strength > threshold) * 255
        mask[:y0] = 0
        mask[int(.98*h):] = 0
        count, labels, stats, centers = cv2.connectedComponentsWithStats(mask, 8)
        candidates, boundary_labels = [], []
        for label in range(1, count):
            x, y, bw, bh, area = stats[label]
            if bh > .20*h or (area > .012*w*h and bh > .10*h):
                boundary_labels.append(label)
                continue
            if area < 4 or area > .012*w*h or bw > .22*w or bh < 2:
                continue
            cx, cy = centers[label]
            if cy < y0+3 or bw > 9*bh:
                continue
            patch = strength[y:y+bh, x:x+bw]
            component = labels[y:y+bh, x:x+bw] == label
            quality = min(2., float(patch[component].mean()) / 75) + min(1., area / 80)
            # Anti-aliased subpixel flecks must not become a near-field anchor
            # ahead of a real dash and invalidate the entire selected chain.
            if previous is not None and quality < 1.0:
                continue
            candidates.append((float(cx), float(cy), quality, label))
        candidates = sorted(sorted(candidates, key=lambda p:p[2], reverse=True)[:100], key=lambda p:-p[1])
        paths = []
        for i, p in enumerate(candidates):
            x, y, q, label = p
            anchor_x = .5*w
            if previous and previous.center:
                py = np.array([v[1] for v in previous.center])
                px = np.array([v[0] for v in previous.center])
                order = np.argsort(py)
                anchor_x = np.interp(y/h, py[order], px[order]) * w
            base = q - 4*abs(x-anchor_x)/w if y > .67*h else -10
            best, chain = base, [i]
            for j in range(i):
                prev = candidates[j]
                dy, dx = prev[1]-y, x-prev[0]
                if not 5 <= dy <= .25*h or abs(dx) > .16*w + .9*dy:
                    continue
                prior_score, prior_chain = paths[j]
                score = prior_score + q + dy/h*5 - abs(dx)/w*2
                if len(prior_chain)>1:
                    before = candidates[prior_chain[-2]]
                    old_slope = (prev[0]-before[0]) / max(5, before[1]-prev[1])
                    score -= min(3., abs(dx/dy-old_slope)) * .55
                if score > best:
                    best, chain = score, prior_chain+[i]
            paths.append((best, chain))
        if not paths:
            return 0., [], [], [], mask, labels, []
        _, chain = max(paths, key=lambda item:item[0])
        points = [candidates[i] for i in chain]
        span = (points[0][1]-points[-1][1])/h
        score = float(np.clip(.35*min(1,len(points)/5)+.45*min(1,span/.30)+.20*min(1,np.mean([p[2] for p in points])/2),0,1))
        if (len(points)<3 or span<.14 or points[0][1]<.70*h
                or abs(points[0][0]/w-.5)>.23 or points[0][2]<1.0):
            score *= .25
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
        center_sorted = sorted(points, key=lambda p:p[1])
        for yy in np.linspace(max(y0+5,points[-1][1]), points[0][1], 7):
            xx = np.interp(yy,[p[1] for p in center_sorted],[p[0] for p in center_sorted])
            xs = np.where(boundary_mask[max(0,int(yy)-2):int(yy)+3].any(axis=0))[0]
            lx, rx = xs[xs<xx-.035*w], xs[xs>xx+.035*w]
            if len(lx): left.append((float(lx[-1])/w,float(yy)/h))
            if len(rx): right.append((float(rx[0])/w,float(yy)/h))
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
        if (len(left)<3 or len(right)<3) and partial_supported:
            score = min(score,.68)
        elif len(left)<3 or len(right)<3 or not enough_quality:
            score *= .35
        else:
            ly,lx=zip(*[(y,x) for x,y in left])
            ry,rx=zip(*[(y,x) for x,y in right])
            bracketed=sum(np.interp(p[1]/h,ly,lx)<p[0]/w<np.interp(p[1]/h,ry,rx) for p in points)
            if bracketed < .8*len(points):
                score *= .35
        if previous and previous.center:
            old=sorted(previous.center,key=lambda p:p[1])
            overlapping=[p for p in points if old[0][1] <= p[1]/h <= old[-1][1]]
            if len(overlapping)>=3:
                error=[abs(p[0]/w-np.interp(p[1]/h,[v[1] for v in old],
                                          [v[0] for v in old])) for p in overlapping]
                if float(np.median(error))>.10:
                    score *= .35
        return score, points, left, right, mask, labels, [p[3] for p in points]

    def process(self, image, frame_id=0, timestamp_s=None):
        started = time.perf_counter()
        now = time.monotonic() if timestamp_s is None else timestamp_s
        if image is None or image.ndim != 3 or image.shape[2] != 3:
            raise ValueError("Expected a BGR image")
        h = round(image.shape[0]*self.width/image.shape[1])
        frame = cv2.resize(image,(self.width,h),interpolation=cv2.INTER_AREA)
        gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
        smooth = cv2.GaussianBlur(gray,(3,3),0).astype(np.float32)
        contrast = smooth-cv2.GaussianBlur(smooth,(0,0),5)
        edges = cv2.Canny(smooth.astype(np.uint8),65,160)
        y0 = int(self.horizon*h)
        blur = float(cv2.Laplacian(gray[y0:],cv2.CV_32F).var())
        prior=self.previous if self.previous_time is not None and 0<=now-self.previous_time<=self.prediction_ttl else None
        hypotheses = {name:self._hypothesis(contrast,sign,y0,prior,edges)
                      for name,sign in [("light-markings",1),("dark-markings",-1)]}
        chosen = max(hypotheses,key=lambda k:hypotheses[k][0])
        if self.polarity and chosen != self.polarity and hypotheses[self.polarity][0] >= .70*hypotheses[chosen][0]:
            chosen = self.polarity
        score, points, left, right, mask, labels, selected = hypotheses[chosen]
        semantic = np.full_like(frame,(30,30,30))
        center = [(p[0]/self.width,p[1]/h) for p in points]
        valid = score>=.58 and blur>=12
        state, reason = "measured", ""
        if not valid:
            state, reason, center, left, right = "unknown", "insufficient-geometric-evidence", [], [], []
            score = min(score,.4)
            if blur < 12:
                reason = "low-image-detail"
            inference_prior=self.previous if self.previous_time is not None and 0<=now-self.previous_time<=.5 else None
            inferred,il,ir=self._infer_between_boundaries(contrast,inference_prior,y0) if blur>=12 else ([],[],[])
            if inferred:
                state,center,left,right="inferred",inferred,il,ir
                score=.60
                reason="fresh-boundaries-center-inferred"
            elif self.previous and self.previous_time is not None and 0 <= now-self.previous_time <= self.prediction_ttl and blur>=12:
                state, center = "predicted", list(self.previous.center)
                score = min(.45,self.previous.confidence*.65)
        else:
            self.polarity = chosen
        if state in {"measured","inferred"} and left and right:
            polygon = np.array([(int(x*self.width),int(y*h)) for x,y in left+list(reversed(right))],np.int32)
            cv2.fillPoly(semantic,[polygon],(120,105,30))
        if state in {"measured","inferred"}:
            if valid: semantic[np.isin(labels,selected)] = (40,220,255)
            for boundary in (left,right):
                if len(boundary)>1:
                    cv2.polylines(semantic,[np.array([(int(x*self.width),int(y*h)) for x,y in boundary],np.int32)],False,(225,85,220),2)
        for x,y in center:
            point_color={"predicted":(210,240,75),"inferred":(0,150,255)}.get(state,(40,220,255))
            cv2.circle(semantic,(int(x*self.width),int(y*h)),3,point_color,-1)
        result = RoadObservation(frame_id,state,score,chosen,center,left,right,
                                 (time.perf_counter()-started)*1000,reason,semantic)
        if valid:
            self.previous, self.previous_time = result, now
        return result
