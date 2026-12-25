"""Connected-component admission for the instrumented measurement cell.

An object that crosses a reference strip cannot be measured by extrapolating
the strip residual. Reject the entire component after labelling it. The
underlying pixels are still used for scene display and obstacle detection.
"""
import numpy as np
import cv2

def admitted(q):
    if q.shape!=(480,640) or q.dtype!=np.uint16:
        raise ValueError("VGA Q6 required")
    fg=((q>=64)&(q<=6080)).astype("u1")
    n,index,stats,_=cv2.connectedComponentsWithStatsWithAlgorithm(fg,4,cv2.CV_32S,cv2.CCL_WU)
    x,y,w,h,a=stats.T
    accept=(x>158)&(x+w<=482)&(y>8)&(y+h<=471)&(w>=7)&(h>=7)&(a>=121)
    accept[0]=False
    return np.where(accept[index],q,np.uint16(0)),dict(
        components=n-1,fg=int(q.size-stats[0,4]),admissible=int(accept.sum()))

def agrees(corners,proposal):
    """Require correspondence between the *same* host and hardware object."""
    if proposal is None:return False
    a=np.asarray(corners,float)
    if a.shape!=(8,2) or not np.isfinite(a).all():return False
    lo=a.min(0);hi=a.max(0)
    if not ((lo>[158,8]).all() and (hi<[482,471]).all()):return False
    p=np.array([proposal["x0"],proposal["y0"]],float)
    q=np.array([proposal["x1"]+1,proposal["y1"]+1],float)
    overlap=np.prod(np.maximum(np.minimum(hi,q)-np.maximum(lo,p),0))
    union=np.prod(hi-lo)+np.prod(q-p)-overlap
    return bool(union>0 and 2*overlap>=union)
