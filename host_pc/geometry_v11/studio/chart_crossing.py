"""Challenge *all* site candidates before assigning an object identity.

An accurate XYZ on the exposed fragment of a box is not a reliable
detection of a free object. A closer screen can cut the component in two,
including a small component whose own window excludes the occluder.
Look across that window and a surrounding margin in the same exposure.
"""
import numpy as np
from ..panels import need


def scan(q,c,d,lo,hi,vertical):
    """A nearer band spanning the observation, or an abrupt depth step.

    Each scan station is a line of 47 native returns. No disparity is
    synthesized at invalid pixels. Scan *both* ways across a discontinuity.
    A continuous sloping support has a shallow extrapolated jump even if
    it becomes much closer a short distance past the contact line.
    """
    x,y=lo
    xx,yy=hi
    if not vertical:
        q,c=q.T,c.T
        x,y,xx,yy=y,x,yy,xx
    pad=int(np.clip(.65*(yy-y),30.,92.))
    span=xx-x
    u=np.rint(np.linspace(max(x-.1*span,0.),min(xx+.1*span,q.shape[1]-1),47)).astype(int)
    v=np.arange(max(0,int(y)-pad),min(q.shape[0],int(yy)+pad+1),2)[:,None]
    if len(v)<17 or np.ptp(u)<12:return False
    disp=q[v,u]*(1./64.)
    valid=((c[v,u]&18)==2)&(disp>=2.)&(disp<96.)
    near=valid&(disp>d+max(1.25,.20*d))
    # A printed patch within a face can produce a coherent false
    # disparity, but its outer fifths still see the underlying object.
    # Missing returns count against support, never as a foreground hit.
    # Slanted barriers can have a smaller absolute disparity on
    # one flank. Insist on a clear central jump and corroborate it
    # at the ends with a smaller, still independent, depth increase.
    ends=valid&(disp>d+max(.48,.08*d))
    near_n=near.sum(1)
    broad=((near_n>=10)&(near_n>.50*valid.sum(1))&
           (ends[:,:10].sum(1)>=2)&(ends[:,-10:].sum(1)>=2))
    if (broad[1:]&broad[:-1]).sum()<2:return False
    same=valid&(abs(disp-d)<np.clip(.11*d,.72,3.))
    core=(same.sum(1)>=12)&(near.sum(1)<9)
    # A wide occluder spans the target and the same surface reappears.
    # Two isolated peaks or a single wire are insufficient.
    crossed=np.flatnonzero(broad & (np.convolve(broad.astype(int),[1]*5,'same')>=3))
    inside=np.flatnonzero(core)
    if len(inside)<3 or not len(crossed):return False
    ridges=crossed[:,None]-inside
    if ((np.sum((ridges>=3)&(ridges<=23),1)>=2)&
            (np.sum((ridges<=-3)&(ridges>=-23),1)>=2)).any():return True
    # Without reappearance we need a geometric jump. Estimate the
    # post-edge slope and project back to an actual pre-edge support.
    # A smooth ground plane, by itself, never defines an opaque step.
    rows=np.flatnonzero(broad|core)
    # Do not condition the slope estimate on values exceeding the
    # threshold. That would select only the upper tail near contact.
    src=valid[rows]
    order=np.sort(np.where(src,disp[rows],np.inf),axis=1)
    mid=order[np.arange(len(rows)),src.sum(1)//2]
    curve=np.full(len(v),np.nan)
    curve[rows]=mid
    for forward in (1,-1):
        a=curve[::forward]
        b=broad[::forward]
        inside=core[::forward]
        probe=np.flatnonzero(b[:-8]&b[4:-4]&b[8:])
        if len(probe)<2:continue
        pre=probe[:,None]-np.arange(3,12)
        safe=np.maximum(pre,0)
        delta=a[probe,None]-a[safe]
        slope=(a[probe+8]-a[probe])*.125
        residual=delta-np.maximum(slope[:,None],0.)*(probe[:,None]-safe)
        support=(pre>=0)&inside[safe]&(residual>max(.18*d,1.2))
        if np.count_nonzero(support.sum(1)>=2)>=2:return True
    return False


def verify(data,region,d):
    q,c=data[2:]
    a=np.asarray(region,float).reshape(-1,2)
    lo,hi=a.min(0),a.max(0)
    need(np.isfinite(a).all() and 1.5<d<96. and (lo>=0).all() and (hi<=[639.,479.]).all(),
         "invalid_extent")
    for vertical in (True,False):
        need(not scan(q,c,d,lo,hi,vertical),"crossing_layer")
