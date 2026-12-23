"""Contact and occlusion differ in how measured inverse depth changes.

For an upright face supported on a plane, the two disparity planes intersect
at the line of contact. A constant nearer screen below the face has no such
intersection. Only discount the portion with positive evidence of contact.
"""
import cv2
import numpy as np
from ..panels import need


def contact(x,y,lower,span,residual,usable):
    """Return a mask for a measured support, or None if no plane meets the face.

    The layout is parallel vertical scanlines (number of rays, y coordinates).
    Fit residual disparity as a plane after subtracting the front prediction.
    No target height, brightness, camera pose, or reference range is needed.
    """
    anchor = float(np.mean(x))
    u,v = np.broadcast_arrays(x-anchor,y-lower)
    outside = usable & (v >= 1.) & (residual>.25)
    if outside.sum() < 44 or np.count_nonzero(outside.sum(1)>=4)<7:
        return None
    a,b = u[outside],v[outside]
    d = residual[outside]
    if np.ptp(b)<7 or np.ptp(a)<10:
        return None
    mat = np.column_stack((a,b,np.ones(len(b))))
    w = np.ones(len(b))
    for _ in range(4):
        gram = (mat.T*w)@mat
        try:
            theta = np.linalg.solve(gram,(mat.T*w)@d)
        except np.linalg.LinAlgError:
            return None
        delta = d-mat@theta
        w = 1./(1.+(delta/.45)**2)**2
    slope,dy,bias = theta
    if not (.012 < dy < 1. and abs(slope)<.5*dy):
        return None
    supported = abs(delta)<.59
    if supported.sum()<40 or supported.mean()<.65:
        return None
    # Intersection must pass near the lower boundary, on most scanlines.
    hit = -(slope*(x-anchor)+bias)/dy
    if np.mean(abs(hit)<=np.clip(.16*span,7.,18.))<.72:
        return None
    continuation = slope*u + dy*v + bias
    inliers = usable & (v>=hit-1.) & (abs(continuation-residual)<.75)
    if (np.mean(inliers.sum(1)>=4)<.59 or
        np.mean((inliers&(abs(v-hit)<8.)).sum(1)>=2)<.53):
        return None
    return inliers


def blocked(ahead,conf,disp,pad):
    """A foreground fence needs spatial support, even at low confidence.

    A wide object with few textured pixels can still be an occluder. Retain
    weak but connected barriers. Random speckle at different columns on each
    row does not establish a layer between the observer and the target.
    """
    triple = ahead[:,2:] & ahead[:,1:-1] & ahead[:,:-2]
    if not triple.any():
        return False
    # Weak, unrelated peaks at successive pixels cannot form a physical
    # contour. Keep a continuous layer even if the axis check is absent.
    center = disp[:,1:-1]
    smooth = (np.maximum(abs(center-disp[:,2:]),abs(center-disp[:,:-2]))
              <= np.maximum(.75,.04*center))
    triple &= smooth | ((conf[:,1:-1]&210)==194)
    votes = np.mean(triple.sum(1)>=max(2.,.08*pad))
    strong = triple&((conf[:,1:-1]&210)==194)
    if votes >= .36 and np.mean(strong.any(axis=1)) >= .36:
        return True
    # Join neighbours across a slope of up to one acquisition rib.
    band = cv2.dilate(triple.astype("u1"),np.ones((1,3),"u1"))
    count,_,regions,_ = cv2.connectedComponentsWithStats(band,connectivity=8)
    return count>1 and bool(np.max(regions[1:,cv2.CC_STAT_HEIGHT])>=.36*len(ahead))


def layer_test(data, lo, hi, plane):
    """Reject a truncated support and a nearer layer crossing either flank.

    The left match domain itself ends at x-d=0. Looking at the left image
    bounds alone accepts a partial graphic when its other eye is clipped.
    Sample along and across the region, using measured disparity ordering.
    """
    q,c = data[2:]
    a,b,k = plane
    for dim in (0,1):
        other = 1-dim
        l,h = lo[dim],hi[dim]
        s,t = lo[other],hi[other]
        pad = int(np.clip(.38*(h-l),18.,42.))
        axis = np.arange(max(0,int(l)-pad),min(q.shape[1-dim],int(h)+pad+1))
        ribs = np.rint(np.linspace(s+.2*(t-s),t-.2*(t-s),17)).astype(int)
        x,y = (axis[None,:],ribs[:,None]) if dim==0 else (ribs[:,None],axis[None,:])
        disp = q[y,x] / 64.
        conf = c[y,x]
        expected = x*a+y*b+k
        valid = ((conf & 18)==2)&(disp>=2.)&(disp<96.)
        same = valid&(abs(disp-expected)<np.clip(.03*expected,.4,.8))
        edge = ((x-disp<=16.)|(x>=629)) if dim==0 else ((y<=10)|(y>=469))
        need(np.mean(np.sum(same&edge,axis=1)>=2)<.30, "truncated_field")
        ahead = valid&(disp-expected > np.maximum(1.,.083*expected))
        if dim==1 and ahead.any():
            support = contact(x,y,h,h-l,disp-expected,valid)
            if support is not None:
                ahead = ahead & ~support
        need(not blocked(ahead,conf,disp,pad),"nearer_layer")


def flanks(data,ref,lo,hi,inv):
    # A picture inside a wall continues at the same depth on both sides.
    # Look for background beyond both flanks and veto foreground occluders.
    # No inferred boundary is used as a measured dimension.
    q,c=data[2:]
    span=hi-lo
    half=int(min(270,max(span[0]*1.4,65.)))
    x=np.arange(max(4,int(ref[0])-half),min(636,int(ref[0])+half+1))
    y=np.unique(np.rint(np.linspace(lo[1]+.16*span[1],hi[1]-.16*span[1],19)).astype(int))
    part=np.ix_(y,x)
    d=q[part]/64.
    conf=c[part]
    ok=((conf&18)==2)&(d>=2.)&(d<96.)
    pred=inv[0]*x+inv[1]*y[:,None]+inv[2]
    tol=np.clip(pred*.034,.44,1.25)
    core=(x>lo[0]+.10*span[0])&(x<hi[0]-.10*span[0])
    need(core.any(),"patch_empty")
    near=ok&(d>pred+tol*2.)
    # Use measured spatial coherence, not a raw outlier count.
    need(not blocked(near[:,core],conf[:,core],d[:,core],0.),"interrupted_patch")
    rows=[]
    for sign in (-1.,1.):
        bound=lo[0] if sign<0. else hi[0]
        flank=(x-bound)*sign
        samples=(flank>=5.)&(flank<=max(35.,.60*span[0]))
        need(samples.sum()>=12,"patch_margin")
        behind=np.count_nonzero((ok&(d+tol<pred))[:,samples],axis=1)
        ahead=np.count_nonzero(near[:,samples],axis=1)
        seats=int(np.sum((behind>=5)&(behind>=.20*samples.sum())&(ahead<behind)))
        need(seats>=.38*len(y),"unverified_flank")
        rows.append(seats)
    return [*rows,len(y)]
