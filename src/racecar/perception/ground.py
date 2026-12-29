"""Relative ground geometry learned from the road itself; no metric calibration.

A rigid forward camera sees the flat track below one fixed horizon row. Straight
lane edges and the dashed line meet on that row, so it can be measured while
driving. Every point below it then maps to the floor in units of camera height:

    depth Z = focal / (y - horizon)      sideways X = (x - .5) / (y - horizon)

(y scaled to image-width units). Distances on the floor allow physical questions
that are unreliable in the image: is this edge about half a lane from the dashes,
should the missing edge have been visible, and is the car still inside the lane?
"""
from collections import deque

import numpy as np


# Horizontal focal length / image width, measured from the owner's recordings:
# known lane width and dash pitch give about 253 px at 640 px width. Lane-relative
# decisions compare floor distances with each other, so they tolerate its error.
FOCAL=.395
# Horizon row / image height of the rigidly mounted camera in every recording
# (.596-.606); used only until the road in view has confirmed its own value.
DEFAULT_HORIZON=.598


def _distances(points,line):
    """Distance of each floor point to a polyline and the signed side of it."""
    a,b=line[:-1],line[1:]
    along=b-a;length=np.maximum(1e-9,(along**2).sum(axis=1))
    offset=points[:,None]-a[None]
    t=np.clip((offset*along).sum(axis=2)/length,0,1)
    gap=offset-t[...,None]*along
    squared=(gap**2).sum(axis=2);best=np.argmin(squared,axis=1);rows=np.arange(len(points))
    side=along[best,1]*gap[rows,best,0]-along[best,0]*gap[rows,best,1]
    return np.sqrt(squared[rows,best]),np.sign(side)  # Positive: right of near-to-far travel.


class GroundGeometry:
    def __init__(self,focal=FOCAL,memory=90,minimum=3):
        self.focal,self.minimum=focal,minimum
        self.horizons=deque(maxlen=memory);self.half_widths=deque(maxlen=memory)

    def reset(self):
        self.horizons.clear();self.half_widths.clear()

    @property
    def horizon(self):
        return float(np.median(self.horizons)) if len(self.horizons)>=self.minimum else None

    @property
    def half_width(self):
        return float(np.median(self.half_widths)) if len(self.half_widths)>=self.minimum else None

    @property
    def ready(self): return self.horizon is not None and self.half_width is not None

    def floor(self,points,aspect,horizon=None):
        points=np.asarray(points,float).reshape(-1,2)
        below=np.maximum(1e-3,(points[:,1]-(self.horizon if horizon is None else horizon))*aspect)
        return np.column_stack(((points[:,0]-.5)/below,self.focal/below))

    def image(self,floor,aspect):
        below=self.focal/np.maximum(1e-3,floor[:,1])
        return np.column_stack((.5+floor[:,0]*below,self.horizon+below/aspect))

    def forward_stretch(self,y,aspect):
        """Undo foreshortening: floor length per image row relative to per column."""
        return self.focal/max(1e-3,(y-self.horizon)*aspect)

    def length(self,top,bottom,aspect):
        """Forward floor length between two image rows, in half lanes."""
        far,near=[self.focal/max(1e-3,(y-self.horizon)*aspect) for y in (top,bottom)]
        return (far-near)/self.half_width

    @staticmethod
    def _extended(chain):
        """Continue the dashed line by its end tangents, near to far."""
        chain=chain[np.argsort(chain[:,1])]
        head,tail=chain[0]-chain[1],chain[-1]-chain[-2]
        return np.vstack((chain[0]+head/max(1e-6,np.linalg.norm(head))*4,chain,
                          chain[-1]+tail/max(1e-6,np.linalg.norm(tail))*1.5))

    def check(self,center,left,right,aspect):
        """Validate edges against the dashes on the floor.

        Returns plausible left/right edge points and the reason for rejection
        ('' when the lane is supported). Never invents a missing edge.
        """
        chain=self._extended(self.floor(center,aspect));half=self.half_width
        kept,distance=[],[]
        for edge,sign in ((left,-1),(right,1)):
            if not edge:
                kept.append([]);distance.append(np.zeros(0));continue
            gap,side=_distances(self.floor(edge,aspect),chain)
            good=(side==sign)&(gap>.5*half)&(gap<2.2*half)
            kept.append([p for p,ok in zip(edge,good) if ok]);distance.append(gap[good])
        left,right=kept
        car,side=_distances(np.array([[0.,1.2]]),chain)
        toward=distance[0] if side[0]>0 else distance[1]
        # Near rows come last. A locally narrow lane therefore limits the car by
        # its own measured edge, not by a remembered average width.
        limit=float(np.median(toward[-3:])) if len(toward)>=3 else half
        if car[0]>.95*limit: return left,right,'vehicle-outside-lane'
        if len(left)>=3 and len(right)>=3:
            wide=[np.std(d)/np.mean(d) for d in distance]
            across=sorted(float(np.median(d)) for d in distance)
            # Dashes mark the middle, allowing for an imprecise hand-drawn line.
            regular=max(wide)<.40 and across[1]<1.9*across[0]
            return left,right,'' if regular else 'irregular-lane-edges'
        if max(len(left),len(right))<4: return left,right,'missing-boundaries'
        observed,missing=(0,1) if len(left)>=len(right) else (1,0)
        if np.std(distance[observed])/np.mean(distance[observed])>=.25:
            return left,right,'irregular-lane-edges'
        # One edge is enough only when the other is expected outside the picture.
        middle=chain[1:-1];tangent=np.gradient(middle,axis=0)
        normal=np.column_stack((tangent[:,1],-tangent[:,0]))/np.maximum(1e-9,np.linalg.norm(tangent,axis=1))[:,None]
        # A corner may be wider than usual; the edge in view shows by how much.
        local=max(half,float(np.median(distance[observed])))
        # Inside a bend the lane widens: there the edge may be as far away as any
        # accepted edge, so it is missing only if it would be visible even then.
        first,last=middle[1]-middle[0],middle[-1]-middle[-2]
        turn=np.arctan2(last[0]*first[1]-last[1]*first[0],first@last)  # Positive: right.
        if abs(turn)>.35 and (turn>0)==(missing==1): local=max(local,2.2*half)
        expected=self.image(middle+(1 if missing==1 else -1)*local*normal,aspect)
        visible=(expected[:,0]>.03)&(expected[:,0]<.97)&(expected[:,1]<.96)
        return left,right,'' if visible.mean()<=.5 else 'visible-boundary-missing'

    def regular_edges(self,center,left,right,aspect):
        """The edges that run evenly beside the dashes; an uneven one becomes [].

        How far one side is compared with the other does not matter here: the
        owner's hand-drawn lane is 1.5 half lanes wide on the outside of the first
        turn and .73 on its inside.
        """
        chain=self._extended(self.floor(center,aspect));out=[]
        for edge in (left,right):
            gap=_distances(self.floor(edge,aspect),chain)[0] if len(edge)>=3 else np.zeros(0)
            out.append(edge if len(gap) and np.std(gap)/np.mean(gap)<.40 else [])
        return out

    def solid_edge(self,center,pixels,aspect,sign):
        """Points of one ink component if it is a solid lane edge on that side.

        Image rows miss the inner edge of a bend, which lies beside the path on the
        floor but not beside it in the picture. An edge must run alongside the
        dashes at a plausible distance and be longer than any dash.
        """
        spots=self.floor(pixels,aspect);half=self.half_width
        gap,side=_distances(spots,self._extended(self.floor(center,aspect)))
        good=(side==sign)&(gap>.5*half)&(gap<2.2*half)
        if good.sum()<20 or good.mean()<.5 or np.linalg.norm(np.ptp(spots[good],axis=0))<1.2*half: return []
        spots,pixels=spots[good],np.asarray(pixels)[good]
        rows=np.linspace(pixels[:,1].min(),pixels[:,1].max(),8);out=[]
        for low,high in zip(rows[:-1],rows[1:]):
            band=pixels[(pixels[:,1]>=low)&(pixels[:,1]<=high)]
            if len(band): out.append(tuple(float(v) for v in band.mean(axis=0)))
        return out

    def path_shift(self,center,previous,aspect):
        """Typical sideways distance between two dashed paths, in half lanes.

        Driving along the path slides dashes forward but keeps them on the same
        floor curve, so this stays small in a bend where image columns move fast.
        """
        gap,_=_distances(self.floor(center,aspect),self._extended(self.floor(previous,aspect)))
        return float(np.median(gap))/self.half_width

    def find_horizon(self,center,left,right,aspect):
        """Cold start: the horizon that turns these edges into the most even lane.

        Returns (horizon, relative width spread). Furniture and desk edges have no
        horizon that makes them lane-like. Points above a candidate are ignored,
        because a real chain may at first include one background blob.
        """
        best=(None,np.inf)
        for horizon in np.arange(.30,.67,.02):
            parts=[[p for p in side if p[1]>horizon+.02] for side in (center,left,right)]
            if min(map(len,parts))<3 or np.ptp([p[1] for p in parts[0]])<.14: continue
            chain=self._extended(self.floor(parts[0],aspect,horizon));spread=0.
            for edge,sign in ((parts[1],-1),(parts[2],1)):
                gap,side=_distances(self.floor(edge,aspect,horizon),chain)
                if np.mean(side==sign)<.8: spread=np.inf;break
                spread=max(spread,float(np.std(gap)/max(1e-6,np.mean(gap))))
            if spread<best[1]: best=(float(horizon),spread)
        return best

    def observe(self,center,left,right,aspect):
        """Learn from an accepted frame with both edges in view."""
        if min(len(center),len(left),len(right))<3: return
        lines=[]
        for points in (center,left,right):
            p=np.asarray(points,float);fit=np.polyfit(p[:,1],p[:,0],1)
            if np.max(np.abs(np.polyval(fit,p[:,1])-p[:,0]))>.012: lines=[];break
            lines.append(fit)
        if lines:
            middle,l,r=lines
            if r[0]-l[0]>.3:
                row=(l[1]-r[1])/(r[0]-l[0])
                # Only a straight lane has all three lines meeting on the horizon.
                if (.2<row<min(p[1] for p in center)-.005 and
                        abs(np.polyval(middle,row)-np.polyval(l,row))<.03):
                    self.horizons.append(float(row))
        if self.horizon is None: return
        chain=self._extended(self.floor(center,aspect));gaps=[]
        for edge,sign in ((left,-1),(right,1)):
            gap,side=_distances(self.floor(edge,aspect),chain)
            if np.mean(side==sign)<.8 or np.std(gap)/np.mean(gap)>.35: return
            gaps.append(float(np.median(gap)))
        # A car standing in the wide part of a turn must not widen its idea of the lane.
        half=sum(gaps)/2
        if max(gaps)<1.8*min(gaps) and (self.half_width is None or half<1.25*self.half_width): self.half_widths.append(half)
