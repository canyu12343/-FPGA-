"""Depth jumps along physical edges on the original left sensor grid."""
import numpy as np
from ..panels import need


def blocked(poly,plane,q,c):
    """Look beyond the right-angle face, even when depth samples have holes.

    A continuous support may become closer as we move away from the
    contact. Regress that change in native disparity. Only a substantial
    positive intercept qualifies as a competing nearer layer. The sensor
    flags, not rectified brightness, decide which depth returns exist.
    """
    v=np.asarray(poly,float)
    e=np.roll(v,-1,axis=0)-v
    size=np.linalg.norm(e,axis=1)
    need(min(size)>1.,"collapsed_border")
    normal=e[:,[1,0]]*[1.,-1.]/size[:,None]
    s=(v-v.mean(0))
    normal*=np.sign(np.sum(s*normal,axis=1))[:,None]
    base=v[:,None,:]+e[:,None,:]*np.linspace(.135,.865,37)[:,None]
    offsets=np.arange(5.,23.)
    uv=base[:,:,None,:]+normal[:,None,None,:]*offsets[:,None]
    x,y=np.rint(uv).astype(int).transpose(3,0,1,2)
    valid=(x>0)&(x<639)&(y>0)&(y<479)
    x,y=x.clip(0,639),y.clip(0,479)
    d=q[y,x]/64.
    good=valid&((c[y,x]&18)==2)&(d>=2.)&(d<96.)
    expected=x*plane[0]+y*plane[1]+plane[2]
    residual=d-expected
    near=good&(residual>np.maximum(.85,.08*expected))
    if np.max(near.sum((1,2)))<.18*near[0].size:return False
    # Balance along-edge intervals. A single corner or depth speckle is
    # insufficient. Two spans separated by invalid samples can still be
    # observations of the same wide opaque screen.
    for ok,active,error,pred in zip(good,near,residual,expected,strict=True):
        if active.sum()<.18*active.size or active.sum()<.52*ok.sum():continue
        if np.mean(active.sum(1)>=4)<.38:continue
        x=np.broadcast_to(offsets,ok.shape)[ok]
        y=error[ok]
        if np.ptp(x)<9.:continue
        a=np.column_stack([x,np.ones_like(x)])
        init=float(np.median(y))
        w=1./np.hypot(1.,(y-init)/.7)
        for _ in range(4):
            val,_,rank,_=np.linalg.lstsq(a*w[:,None],y*w,rcond=None)
            need(rank==2,"short_exterior")
            r=y-a@val
            w=1./np.hypot(1.,r/.5)
        # At a true depth discontinuity a mixed disparity near the
        # silhouette is expected. Insist on both an absolute gap and a
        # gap well above the scatter. A noisy half-occlusion is not a
        # reason to trust the foreground silhouette as an object edge.
        noise=float(np.median(abs(r)))
        if val[1]>max(.88,.1*np.median(pred[ok]),4.*noise):return True
    return False
