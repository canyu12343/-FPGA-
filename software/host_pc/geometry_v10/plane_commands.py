"""Turn an observed support plane into atomic plane-gate commands.

For static workpieces use a preflight Q6 frame or a captured Q6 replay. This
builds no depth and sends no command. A missing table must invalidate the
configuration. A previous configuration may not be carried across a camera move.
"""
import numpy as np
from observation_map_v9 import table
from udp_contest_v9 import reliable
from contest_geometry_v9 import camera_ok

def signed(a,width):
    if not np.isfinite(a) or not -(1<<(width-1))<=round(a)<(1<<(width-1)):
        raise ValueError("register_range")
    return int(round(a))

def preflight(q,c,cam):
    camera_ok(cam)
    if q.dtype!="<u2" or c.dtype!="u1" or q.ndim!=2 or c.shape!=q.shape or min(q.shape)<32:
        raise ValueError("bad_stereo_planes")
    fx,fy,cx,cy,B,dc=coeff=tuple(float(cam[k]) for k in ("fx","fy","cx","cy","baseline_mm","d_cx"))
    p,sigma,far,n,dist=table(q,c,coeff)
    # Full Q6 disparity = ax+by+c. p is in normalized camera rays and
    # excludes principal-point disparity. Restore dc prior to quantization.
    a=p[0]/fx
    b=p[1]/fy
    o=p[2]+dc-a*cx-b*cy
    h,w=q.shape
    step=max(1,w//160)
    samples=q[:,::step]
    trusted=reliable(samples,c[:,::step])
    yy,xx=np.ogrid[:h,:w:step]
    plane=o+a*xx+b*yy
    # Determine where the support surface becomes visible. A wall above the
    # horizon can be nearer than an extrapolation of the desk. Require both
    # halves of the row and sustained coverage, excluding central occluders.
    good=trusted&(abs(samples*(1./64.)-plane)<=max(.125,3.5*sigma))
    cut=good.shape[1]//2
    supported=(good[:,:cut].mean(1)>=.30)&(good[:,cut:].mean(1)>=.30)
    band=np.flatnonzero(np.convolve(supported.astype('i'),np.ones(8,dtype='i'),'valid')>=7)
    if not len(band) or np.ptp(band)<h*.15:raise ValueError("no_supported_band")
    first=int(band[0]+3)
    # Restrict by plane disparity instead of one rectangular y threshold.
    low=max(far+dc,float(np.median(plane[first])))
    return dict(a=signed(a*2**22,24),b=signed(b*2**22,24),c=signed(o*2**22,32),
                floor=max(1,signed(low*64.,16)),margin=max(1,signed(max(.10,3.5*sigma)*64.,16)),
                dc=signed(64.*dc,16),fb=signed(fx*B*64.,32),sigma_px=sigma,first=first,
                supporters=int(n),distance_mm=float(dist))

def plane_q6(cfg,size):
    y,x=np.ogrid[:size[0],:size[1]]
    return ((cfg["c"]+cfg["b"]*y.astype("int64")+cfg["a"]*x.astype("int64")+32768)>>16).astype("i")
