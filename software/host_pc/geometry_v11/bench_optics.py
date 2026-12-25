"""Optical checks on two already fixed geometric explanations.

Only the fitted solid and the measured support plane are tested. No search
for disparity, camera calibration, box sizes, or new pose is performed here.
Output contains only counts and contrasts. Initial support is always FPGA Q6.
"""
import cv2
import numpy as np
from . import bench_witness
from .panels import need


def correlation(l,r,bins):
    def sums(v):return np.bincount(bins,weights=v)
    total=np.maximum(1,np.bincount(bins))
    a,b=sums(l),sums(r)
    varl=sums(l*l)-a*a/total
    varr=sums(r*r)-b*b/total
    energy=np.sqrt(np.maximum(0.,varl)*np.maximum(0.,varr))
    rho=(sums(l*r)-a*b/total)/np.maximum(1.e-9,energy)
    return np.clip(rho,-1.,1.),energy/total


def optical(data,box,table,noise,dy):
    n,b,_,(fx,fy,cx,cy,B,dc)=table
    need(np.isfinite(dy) and abs(dy)<=.75 and noise>=0.,"different_profile")
    x,y,actual,expected,lo,hi=bench_witness.samples(box,data,table)
    sigma=max(2./64.,float(noise))
    ok=(expected>sigma)&(x>=3)&(y>=3)&(y<data[0].shape[0]-4)
    x,y,a,g=x[ok],y[ok],actual[ok],expected[ok]
    buf=data[1]
    d0=dc-fx*B/b*(n[0]*(x-cx)/fx+n[1]*(y-cy)/fy+n[2])
    d1=d0+g
    good=(x-d1>=3.)&(x-d0<buf.shape[1]-4.)
    x,y,a,g,d0,d1=(v[good] for v in (x,y,a,g,d0,d1))
    need(len(x)>=24,"insufficient_relief")
    # Compare the two fixed reprojections along the same ray from the
    # midpoint of the rig. A horizontal step changes the desk prediction.
    den=2.+B/b*n[0]
    need(den>1.,"invalid_support")
    shift=g/den
    stride=int((hi[0]-lo[0]+10)//11)
    tile=(y-lo[1])//11*stride+(x-lo[0])//11
    count=np.bincount(tile)
    good_q=(a>sigma)&(a>g*.5)&(abs(a-g)<1.)
    qcells=np.bincount(tile,weights=good_q)>=3
    # Average complementary subpixel phases. The same stencil is used
    # for both hypotheses and no best displacement is selected.
    ids=np.tile(tile,2)
    def lift(im,xs,ys):
        xx=np.stack((xs-.25,xs+.25)).astype("f")
        yy=np.stack((ys,ys)).astype("f")
        # OpenCV bounds both map axes. A near carton can cover more
        # than 32,767 pixels even after erosion.
        end=xx.size
        pad=(-end)%512
        def grid(x):return np.pad(x.ravel(),(0,pad)).reshape(-1,512)
        return cv2.remap(im,grid(xx),grid(yy),cv2.INTER_CUBIC).ravel()[:end].astype(float)
    view0,view1=(v.astype("f") for v in data[:2])
    true,vt=correlation(lift(view0,x,y),lift(view1,x-d1,y+dy),ids)
    flat,vf=correlation(lift(view0,x-shift,y),lift(view1,x-d1+shift,y+dy),ids)
    ok=(count>=8)&(np.minimum(vt,vf)>2.**2)&(np.maximum(true,flat)>.5)
    keys=np.flatnonzero(ok)
    strength=(true[ok]-flat[ok])/np.maximum(.01,2.-true[ok]-flat[ok])
    need(len(keys)>=4,"insufficient_texture")
    wins=keys[strength>0]
    support=np.flatnonzero(qcells)
    score=float(strength.mean())
    spread=float(np.std(strength,ddof=1)/np.sqrt(len(strength)))
    return dict(cells=int(len(keys)),wins=int(len(wins)),
        rows=int(len(np.unique(wins//stride))),cols=int(len(np.unique(wins%stride))),
        score=score,spread=spread,correlation=float(np.median(true[ok])),
        measured=int(good_q.sum()),support=int(len(support)),
        rows_q=int(len(np.unique(support//stride))),cols_q=int(len(np.unique(support%stride))),
        expected_px=float(np.median(g)),observed_px=float(np.median(a)),sigma_px=sigma)


def accept(v):
    return (v["score"]>2*v["spread"] and v["wins"]*2>v["cells"] and v["wins"]>=4
            and min(v["rows"],v["cols"])>=2 and v["correlation"]>.75 and
            v["measured"]>=24 and v["support"]>=4 and min(v["rows_q"],v["cols_q"])>=2)
