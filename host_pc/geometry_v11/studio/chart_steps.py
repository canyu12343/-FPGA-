"""Distinguish a printed margin from the silhouette, in both optical views.

A margin makes two optical steps with opposite polarity. In the surface
chart, align the profiles by the already fitted angle. Convolve the proposed
steps with several pixel footprints before any comparison. A second step
needs corroboration from a transition to actual, farther hardware returns.
This step never supplies a depth sample, or creates an unsupported side.
"""
from functools import lru_cache
import cv2
import numpy as np
from .. import panels as p

X=np.arange(-5.,11.,1.)


@lru_cache(maxsize=1)
def bank():
    design=[]
    grid=[]
    for sigma in (.8,1.15,1.6):
        for a in np.arange(-1.5,2.01,.5):
            h=1./(1.+np.exp(-1.7*(X-a)/sigma))
            for b in np.arange(2.,7.51,.5):
                if b-a<2.5:continue
                g=1./(1.+np.exp(-1.7*(X-b)/sigma))
                design.append(np.stack([np.ones_like(X),h,g],axis=1))
                grid.append((a,b))
    design=np.array(design)
    return tuple((x,np.linalg.pinv(x)) for x in (design[:,:,:2],design)),np.array(grid)


def fit(profiles):
    (first,both),grid=bank()
    # The two views may have different brightness, but must identify the
    # same outer step independently and with the same polarity.
    def cost(pair):
        arr,inv=pair
        params=inv@profiles
        residual=arr@params-profiles
        return params,np.sum(residual*residual,axis=1)
    single=cost(first)[1].min(0)
    params,error=cost(both)
    idx=error.argmin(0)
    rows=np.arange(profiles.shape[1])
    a,b=grid[idx].T
    bg,ink,edge=params[idx,:,rows].T
    mse=error[idx,rows]
    if (np.ptp(b)>1. or np.min(abs(edge))<10. or np.min(abs(ink))<20. or
        max(edge)*min(edge)<=0. or (edge*ink>=0.).any() or
        (mse>single*.48).any() or (mse>len(X)*.09*edge**2).any() or
        (np.abs(ink)>200.).any()):
        return None
    return float(np.mean(b))

def margins(data,cam,chart,offsets,shift):
    l,r,t,b=offsets
    edges=np.array([[l,t],[r,t],[r,b],[l,b]])
    u=np.linspace(.16,.84,37)[None,:,None]
    ends=edges[:,None,:]*(1.-u)+np.roll(edges,-1,axis=0)[:,None,:]*u
    direction=np.array([[0.,-1.],[1.,0.],[0.,1.],[-1.,0.]])
    coords=ends[:,:,None,:]+direction[:,None,None,:]*X[:,None]
    mid=edges.mean(0)
    pos=mid+(coords-mid)@p.rotate(shift).T
    surface=chart.center+chart.scale*pos@chart.basis.T
    raw,flags=data[2:]
    uv=p.project(surface,cam,0)
    x,y=np.rint(uv).astype(int).transpose(3,0,1,2)
    x=np.clip(x,0,639)
    y=np.clip(y,0,479)
    d=raw[y,x]/64.
    pred=cam["fx"]*cam["baseline_mm"]/surface[...,2]+cam["d_cx"]
    ok=((flags[y,x]&211)==195)&(d>1.)&(d<96.)
    behind=ok&(d<pred-np.clip(.045*pred,.52,1.))
    reliable=np.mean(behind,axis=1)
    # A distinct depth event outside the ink. At the first optical event,
    # the new layer must not yet be well established. No change at the
    # support line, where there cannot be a free depth break.
    mask=(reliable[:,X>=5.].mean(1)>.43)&(reliable[:,(X>=0.)&(X<=1.)].mean(1)<.26)
    if not np.any(mask):return offsets
    selected=np.flatnonzero(mask)
    traces=[]
    for eye,im in enumerate(data[:2]):
        v=uv[selected] if not eye else p.project(surface[selected],cam,1)
        a=cv2.remap(im,v.astype("f").reshape(-1,len(X),2),None,cv2.INTER_LINEAR)
        traces.append(np.median(a.reshape(len(selected),-1,len(X)),axis=1))
    result=offsets.copy()
    for j,k in enumerate(selected):
        delta=fit(np.stack([a[j] for a in traces],axis=1))
        if delta is None:continue
        beyond=(X>=delta+.5)&(X<=delta+3.5)
        before=(X>=0)&(X<=delta-1.)
        if reliable[k,beyond].mean()<.45 or reliable[k,before].mean()>.25:continue
        index=(2,1,3,0)[k]
        result[index]+=delta*(-1.,1.,1.,-1.)[k]
    return result
