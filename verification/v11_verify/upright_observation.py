"""Stereo pairs of independently localized vertical steps.

The rectified images are read at calibrated angular coordinates. An edge
is detected separately in each eye, without sampling the same guessed
disparity in both. A fixed baseline relates the two angular coordinates.
No image is synthesized, no optical edge disparity fills a Q6 pixel.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from geometry_v11.panels import need
from geometry_v11 import measure


@dataclass(frozen=True)
class Step:
    x: float
    sign: float
    strength: float
    activity: np.ndarray
    spread: float


@dataclass(frozen=True)
class Stereo:
    x: float
    dx: float
    strength: float
    slope: float


def bands(region):
    # Candidate rows are inside observed elevated samples; loose returns at
    # both ends only nominate a region and never determine the actual extent.
    xlo,xhi=np.percentile(region.x,[6.,94.])
    lo,hi=np.percentile(region.y,[18.,74.])
    med=np.median(region.code)
    height=hi-lo
    need(height>8.,"short_band")
    pad=np.clip(4.*height+5.*med,140.,460.)
    return (xlo-pad,xhi+pad,lo,hi,med)


def locate(c,im,band,eye):
    left,right,bottom,top,median=band
    step=.5
    t=np.linspace(bottom,top,49)
    x=np.arange(max(-530.,left-median-5.),min(530.,right+5.),step)
    need(len(x)>44,"small_search")
    # The origin is local to the selected eye, so the chart baseline
    # correction is applied analytically once both lines have been located.
    value,inside=c.sample(im,x[None,:],t[:,None],0.,eye)
    broad=value[:,8:]-value[:,:-8]
    edge=value[:,6:-2]-value[:,2:-6]
    good=inside[:,:-8]&inside[:,8:]
    grad=good*edge/(9.+.66*abs(broad))
    mean=grad.mean(0)
    polarity=np.sign(mean)
    aligned=grad*polarity
    coherence=np.maximum(0.,aligned.mean(0))
    occupancy=(aligned>.12).mean(0)
    power=coherence*np.sqrt(occupancy)*(.5+.5*np.minimum(1.,np.abs(broad).mean(0)/22.))
    power=cv2.GaussianBlur(power[None],(5,1),.84)[0]
    indices=np.flatnonzero((power[1:-1]>power[:-2])&(power[1:-1]>=power[2:])&
                           (occupancy[1:-1]>.32)&(power[1:-1]>.13))+1
    result=[]
    for i in indices[np.argsort(-power[indices])[:48]]:
        if i<7 or i>=len(power)-7:continue
        # Each row localizes a signed derivative maximum within 2 px.
        s=polarity[i]
        roi=s*edge[:,i-4:i+5]
        j=np.argmax(roi,axis=1)+i-4
        k=np.arange(len(j))
        a,b,d=(s*edge[k,j+m] for m in (-1,0,1))
        ok=(b>3.)&(abs(j-i)<4)&good[k,j]&(b>=a)&(b>=d)
        if ok.sum()<16:continue
        xk=x[j+4]+.25*(d-a)/np.maximum(1.e-8,2.*b-a-d)
        loc=np.median(xk[ok])
        dev=abs(xk-loc)
        w=ok*np.clip(b/15.,0.,1.)/(1.+dev**2/.3)
        if w.sum()<7.:continue
        pos=(w*xk).sum()/w.sum()
        score=float(power[i]*np.sqrt(w.sum()/len(w)))
        activity=np.where(ok,np.clip(b/64.,0.,1.),0.)
        result.append(Step(float(pos),float(s),score,activity,float(np.median(dev[ok]))))
    return result


def parallax(c,left,right):
    """The baseline has a small projected depth if there is sensor roll."""
    return (left-right)/(c.u[0]-right*c.t[0]/c.F)


def match(c,eyes,region,limit=18):
    band=bands(region)
    a,b=[locate(c,im,band,eye) for eye,im in enumerate(eyes)]
    matches=[]
    d=band[-1]
    for m in a:
        possible=[]
        for n in b:
            if m.sign!=n.sign:continue
            depth=parallax(c,m.x,n.x)
            if depth<.62*d-.5 or depth>1.45*d+.5:continue
            both=np.sqrt(m.activity*n.activity)
            common=np.mean(both>.035)
            if common<.28:continue
            likeness=np.mean(2.*both/(m.activity+n.activity+.02))
            score=np.sqrt(m.strength*n.strength)*likeness*np.sqrt(common)
            if score<=.025:continue
            rank=score/(1.+((depth-d)/(.24*d+.3))**2)
            possible.append((rank,Stereo(m.x,float(depth),float(score),float(m.spread+n.spread))))
        if possible:matches.append(max(possible,key=lambda z:z[0]))
    result=[]
    for rank,row in sorted(matches,key=lambda z:-z[0]):
        if all(abs(o.x-row.x)>2.5 for o in result):
            result.append(row)
            if len(result)==limit:break
    return result
