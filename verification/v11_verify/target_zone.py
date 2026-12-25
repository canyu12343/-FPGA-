"""Measured, elevated regions for initializing the vertical-silhouette experiment.

This stage never supplies depths. It nominates connected regions only.
The calibrated pose, the measured support and selected Q6 observations
are the entire input. No scene identifiers or preassigned ranges.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from geometry_v11.panels import need


@dataclass(frozen=True)
class Region:
    x: np.ndarray
    y: np.ndarray
    code: np.ndarray
    foot: np.ndarray
    u: np.ndarray
    v: np.ndarray
    core: np.ndarray
    score: float

    def stats(self):
        def spans(v):
            return np.percentile(v,[1,10,50,90,99]).tolist()
        return dict(columns=spans(self.x),rows=spans(self.y),depth=spans(self.code),
                    foot=spans(self.foot),u=spans(self.u),v=spans(self.v),
                    observed=len(self.x),score=float(self.score))


def search(chart,observed,noise):
    q,stable=observed
    need(q.shape==stable.shape==(480,640) and stable.dtype==bool,"bad_grid")
    v,u=np.nonzero(stable&(q>0)&(q<96*64))
    need(len(u)>100,"empty_grid")
    x,y,d=chart.chart(np.c_[u,v],q[v,u]/64.)
    base=d*chart.h/chart.B
    above=base-y
    # At the 3 m end the back of a large target is farther than its centre.
    # Keep extra room for oblique presentations and uncertainty in the ground.
    cutoff=chart.F*chart.B/4200.
    sigma=max(float(noise),.125)
    ok=((d>cutoff)&(above>np.maximum(6.,3.*sigma*chart.h/chart.B))&
        (above>.075*base)&(above<1.8*base)&(base>14.))
    need(np.count_nonzero(ok)>=110,"no_regions")
    x,y,d,base,u,v=[a[ok] for a in (x,y,d,base,u,v)]
    # Only use morphology for association. Never treat its filled pixels
    # as observations. Isolated matches cannot connect two separate patches.
    key=(v//4)*160+(u//4)
    hist=np.bincount(key,minlength=120*160).reshape(120,160)
    good=(hist>=3).astype("u1")
    crowded=cv2.boxFilter(good,cv2.CV_16S,(3,3),normalize=False)>=3
    cells=(good* crowded).astype('u1')
    kernel=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(5,5))
    linked=cv2.morphologyEx(cells,cv2.MORPH_CLOSE,kernel)
    count,labels,stats,_=cv2.connectedComponentsWithStats(linked)
    memberships=labels[v//4,u//4]
    dense=cells[v//4,u//4].astype(bool)
    objects=[]
    for i in range(1,count):
        x0,y0,w,h,mass=stats[i]
        if mass<20 or min(w,h)<4:continue
        ids=dense&(memberships==i)
        if ids.sum()<100:continue
        # Grossly incorrect foreground disparity does not contribute a vote.
        log=np.log(d[ids])
        middle=np.median(log)
        spread=np.median(abs(log-middle))*1.4826
        ids&=abs(np.log(d)-middle)<max(.20,4.*spread)
        if ids.sum()<100:continue
        z=np.stack((x[ids],y[ids]))
        extent=np.ptp(np.percentile(z,[2,98],axis=1),axis=0)
        if min(extent)<13.:continue
        shape=np.percentile((base[ids]-y[ids])/base[ids],[10,90])
        signal=np.sqrt(extent.prod()*ids.sum())*min(1.,np.ptp(shape)/.28)
        if signal<=0.:continue
        objects.append(Region(x[ids],y[ids],d[ids],base[ids],u[ids],v[ids],
                              labels==i,float(signal)))
    need(objects,"no_coherent_target")
    return sorted(objects,key=lambda a:-a.score)
