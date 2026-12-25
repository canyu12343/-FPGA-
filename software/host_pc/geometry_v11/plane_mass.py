"""Calibrated scale-aware alternatives to an absolute count threshold.

For a plane, disparity difference from a height h grows approximately
as d(px)^2*h/(f*B*sin(pitch)). Q6^2/65536 corresponds to about
18 mm along depth at this rig's f*B. It does not require camera pitch
or the distance/shape of the object under test.
"""
from .spatial_proposals import rails,votes
import numpy as np
import cv2


def alternatives(q,c):
    # 96 and 544 are the centres of two 16-sample disparity rails.
    active,l,r,w,ok=rails(q,c,96)
    dx=np.arange(640,dtype='i')-96
    d=q.astype('i')
    error=(d-l[:,None])*448-(r-l)[:,None]*dx
    scale=np.where(active,d,0)
    spread=np.maximum(w[:,None],4)
    support=ok[:,None]&active
    for code,margin in (("iqr",spread),("axial",np.maximum(spread,(scale*scale)>>16))):
        unit=448*margin
        # Count symmetric signed votes. A clipped response limits the
        # influence of a few very large, mistriangulated disparities.
        pos=support&(error>=unit)
        neg=support&(error<=-unit)
        sign=pos.astype('i2')-neg
        bounded=sign+(support&(error>=unit*2))-(support&(error<=-2*unit))
        core=votes(sign,15)
        mass=votes(bounded,15)
        local=votes(sign,7)
        # Architecture controls. Independent box filters share the same input.
        yield "win_"+code,active&(core>=113)
        yield "dual_"+code,active&(local>=25)&(core>=57)
        yield "mass_"+code,active&(mass>=225)
        yield "inside_"+code,active&(local>=13)&(mass>=169)
        yield "lobe_"+code,active&(votes(sign,11)>=61)
        yield "hard_"+code,active&(votes(bounded,7)>=49)


def rank(mask,q):
    n,ids,s,_=cv2.connectedComponentsWithStatsWithAlgorithm(
        mask.astype('u1'),4,cv2.CV_32S,cv2.CCL_WU)
    x,y,w,h,a=s.T
    keep=(x>126)&(x+w<=514)&(y>8)&(y+h<=471)&(w>=7)&(h>=7)&(a>=121)
    keep[0]=False
    def pick(sel):
        ix=np.flatnonzero(sel)
        res=[]
        for k in ix[np.argsort(-a[ix],kind="stable")[:4]]:
            l,t,ww,hh,area=map(int,s[k])
            res.append([l,t,l+ww-1,t+hh-1,area])
        return res
    yield "area",pick(keep)
    # Compare the physical projected silhouette with one baseline square.
    # (sum Q6)^2 <= area^3 * 4096. Compare after exact reduction in Python.
    # The alternative below uses the shorter side as the physical constraint.
    sums=np.bincount(ids.ravel(),weights=q.ravel(),minlength=n).astype('i8')
    yield "scale",pick(keep&(sums<=64*a.astype('i8')*np.minimum(w,h)))
    yield "four",pick(keep&(a>=484))


def variants(q,c):
    for name,mask in alternatives(q,c):
        for key,b in rank(mask,q):
            yield name+"_"+key,b
