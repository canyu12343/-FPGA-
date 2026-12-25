"""Screen one-frame CCL jumps for display only. Never return an old ROI."""
from udp_contest_v9 import CLOCK


def proposal(f):
    c=f["certificate"]
    if not (c["loc_ok"] and not c["loc_error"] and c["found"]):return None
    x,y,u,v=[c[n] for n in ("x0","y0","x1","y1")]
    if not (0<=x<u<f["width"] and 0<=y<v<f["height"] and c["z_mm"]>0):return None
    return x,y,u+1,v+1,c["z_mm"]


def compatible(a,b):
    if b is None:return False
    x,y,u,v,z=a
    X,Y,U,V,Z=b
    overlap=max(0,min(u,U)-max(x,X))*max(0,min(v,V)-max(y,Y))
    union=(u-x)*(v-y)+(U-X)*(V-Y)-overlap
    # A separate object can fill the same image area at a different depth.
    return 2*overlap>=union and 10*abs(z-Z)<=min(z,Z)


def stable(ring):
    if len(ring)<2:return False
    latest=ring[-1]
    candidate=proposal(latest)
    if candidate is None:return False
    b=latest
    for count in range(1,min(3,len(ring))):
        a=ring[-1-count]
        if any(a[k]!=b[k] for k in ("generation","cfg_epoch","calib_id","flags","width","height")):break
        dt=(b["certificate"]["tick"]-a["certificate"]["tick"])&0xffffffffffffffff
        if ((b["frame_id"]-a["frame_id"])&0xffffffff)!=1 or not CLOCK*.025<dt<CLOCK*.045:break
        if compatible(candidate,proposal(a)):return True
        b=a
    return False
