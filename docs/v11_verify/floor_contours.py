"""Photometric evidence for edges of a package on an optically registered floor.

A current pixel is never a match to the reference's object depth. Both
camera brightness signals must distinguish a candidate from the previously
observed floor. Each usable segment must lead to a changed inner strip,
an unchanged outer strip and an optical edge in the *current* exposure.
"""
import numpy as np
import cv2
from geometry_v11 import measure,field_solve,field_corner,panels
from geometry_v11.joint import lines,bundle,uprights
from geometry_v11.optics import projective as pg
from geometry_v11.quality import slabs,static_review,solid_evidence,visibility
from geometry_v11.panels import need


def signal(blank):
    result=[]
    for delta,noise,known in zip(blank.delta,blank.metrics["noise"],blank.valid,strict=True):
        # Scale relative to a robust brightness fit on the measured floor.
        # The transformation applies to background intensities only.
        evidence=abs(delta)/max(6.,3.2*noise)
        result.append(np.where(known,np.minimum(2.,evidence),0.).astype("f"))
    return result


def probes(v,cam):
    edges=np.array([(i,j) for i,j,b in lines.visible(v,cam) if b])
    need(len(edges)>=4,"no_hull")
    uv=lines.projection(v,cam)
    normal=uv[:,edges[:,1]]-uv[:,edges[:,0]]
    length=np.linalg.norm(normal,axis=-1)
    normal=normal[:,:,[1,0]]*[1.,-1.]/np.maximum(.01,length[:,:,None])
    a,b=v[edges[:,0]],v[edges[:,1]]
    sweep=np.linspace(.065,.935,53)
    xyz=a[:,None]+(b-a)[:,None]*sweep[:,None]
    origin=lines.projection(xyz,cam)
    u=origin.mean(2)-uv.mean(1)[:,None]
    normal*=np.where((normal*u).sum(-1)>0.,1.,-1.)[:,:,None]
    return edges,length,origin,normal


def anchors(eyes,blank,pose,range_px=4.):
    # Search in the one-dimensional normal coordinate on a single object.
    # Strong internal print without a transition to empty ground is ineligible.
    edges,length,origin,normal=probes(pose.points(),pose.cam)
    grid=np.arange(-range_px-6.,range_px+6.1,.5)
    xy=origin[:,:,:,None]+normal[:,:,None,None]*grid[:,None]
    def read(data):
        return np.stack([lines.sample(im,loc) for im,loc in zip(data,xy,strict=True)])
    coverage=read([a.astype("f") for a in blank.valid])>.995
    field=read(signal(blank))
    now=read(eyes)
    # Interior and exterior patches centred at 3-5 pixels from a silhouette.
    inner=np.mean(np.stack([field[...,12-j:-12-j] for j in (5,7,9)]),axis=0)
    outer=np.mean(np.stack([field[...,12+j:-(12-j)] for j in (5,7,9)]),axis=0)
    ok=coverage[...,3:-21]&coverage[...,21:-3]&coverage[...,12:-12]
    change=np.clip((inner-outer)/1.5,0.,1.)*np.minimum(1.,inner)
    step=now[...,14:-10]-now[...,10:-14]
    same=(step[0]*step[1])>0.
    pair=change.min(0)*ok.all(0)*same
    both=np.sqrt(abs(step[0]*step[1]))
    g=pair*both/(18.+both)
    x=grid[12:-12]
    mode=np.exp(-.5*(x/(.8*range_px))**2)
    select=(g*mode).argmax(2)
    i,j=np.indices(select.shape)
    best=g[i,j,select]
    raw=abs(step)
    # Fit independently to the two observed optical derivative peaks.
    # The background classifier selects the local search interval only.
    region=abs(np.arange(len(x))-select[...,None])<=2
    peak=np.argmax(raw*region[None],axis=-1)
    def sample(a,off):
        return np.take_along_axis(a,np.clip(peak+off,0,len(x)-1)[...,None],-1)[...,0]
    lo,top,hi=[sample(raw,k) for k in (-1,0,1)]
    curvature=2.*top-lo-hi
    shift=x[peak]+.25*(hi-lo)/np.maximum(.001,curvature)
    good=(length.min(0)[:,None]>12.)&(best>.17)
    good&=((curvature>.1)&(top>=lo)&(top>=hi)&(peak>0)&(peak<len(x)-1)).all(0)
    good&=abs(shift[0]-shift[1])<=.9
    eligible=(good.mean(1)>.26)&(good[:,:21].sum(1)>=4)&(good[:,-21:].sum(1)>=4)
    for k in np.flatnonzero(eligible):
        ref=shift[:,k,good[k]]
        center=np.median(ref,axis=1)
        mad=np.median(abs(ref-center[:,None]),axis=1)
        if max(mad)>.85:eligible[k]=False
        else:good[k]&=(abs(shift[:,k]-center[:,None])<1.75).all(0)
    keep=eligible[:,None]&good
    a,b=np.nonzero(keep)
    need(len(a)>0,"no_confirmed_exit")
    target=origin[:,a,b]+shift[:,a,b,None]*normal[:,a]
    n=np.maximum(1.,np.minimum(15.,length.min(0)/7.))
    spread=np.hypot(.3,.13/np.maximum(.1,best[a,b]))*np.sqrt(53./n[a])
    return lines.Lines(edges[a],target,spread,best.mean(1),np.ones(len(edges),bool),good.mean(1))


def refine(eyes,observed,blank,ref):
    chart=blank.floor.c
    pose=pg.Pose.read(ref["corners"],chart.cam)
    measured=anchors(eyes,blank,pose)
    count=len(np.unique(measured.edges,axis=0))
    need(count>=2,"one_boundary_only")
    data=bundle.quantized_observations(chart.cam,pose.points(),*observed)
    zero=np.zeros_like(data.code)
    system=slabs.System(chart,pose,data,[measured],zero,{},ref["method"])
    adjusted,proof=static_review.evaluate(system)
    return adjusted,dict(boundaries=count,stations=len(measured.edges),certificate=proof)


def foreground(blank,observed):
    """Check change in both eyes at the current native disparity. No fills."""
    c=blank.floor.c
    q,ok=observed
    y,x=np.nonzero(ok&(q>0)&(q<96*64))
    need(len(y)>90,"no_changes")
    code=q[y,x]/64.
    xr=np.rint(x-code).astype(int)
    valid=(xr>=0)&(xr<640)
    xr=xr.clip(0,639)
    a,b=signal(blank)
    prob=np.minimum(a[y,x],b[y,xr])
    # A true elevated return must stand clear of the current support plane.
    offset=code-c.cam["d_cx"]-blank.floor.pred[y,x]
    near=valid&(prob>1.)&(offset>np.maximum(.5,.035*code))
    need(near.sum()>=75,"no_current_foreground")
    seed=np.zeros(q.shape,"u1")
    seed[y[near],x[near]]=1
    core=cv2.morphologyEx(seed,cv2.MORPH_CLOSE,np.ones((9,9),"u1"))
    core=cv2.morphologyEx(core,cv2.MORPH_OPEN,np.ones((3,3),"u1"))
    n,membership,stats,_=cv2.connectedComponentsWithStats(core)
    need(n>1,"no_confirmed_target")
    labels=membership[y,x]
    sizes=np.bincount(labels[near],minlength=n)
    key=1+np.argmax(sizes[1:])
    lo,top,w,h,_=stats[key]
    need(min(w,h)>=14 and sizes[key]>=75,"little_volume")
    main=(labels==key)&near
    d=np.median(code[main])
    reach=near&(abs(code-d)<.21*d)&(x>lo-h)&(x<lo+w+h)&(y>top-.25*h)&(y<top+1.25*h)
    separate=np.bincount(labels[near&~reach],minlength=n)
    separate[[0,key]]=0
    need(max(separate)<.55*sizes[key],"multiple_targets")
    ii=main|reach
    cx,cy,dis=c.chart(np.c_[x[ii],y[ii]],code[ii])
    return field_corner.Cloud(cx,cy,dis,dis*c.h/c.B-cy)


def solve(raw,ev,blank):
    c=blank.floor.c
    region=foreground(blank,ev.observed)
    # A missing background contributes nothing to the intensity preference.
    light=[(im.astype("f")-np.where(val,delta,0.),None,None,sigma)
           for im,val,delta,sigma in zip(ev.eyes,blank.valid,blank.delta,
                                         blank.metrics["noise"],strict=True)]
    r,_=field_solve.two_walls(c,raw,ev.eyes,region,light)
    r.update(method="walls")
    solid_evidence.check(r,c.cam,ev.eyes,ev.observed)
    visibility.check(raw,c.cam,r)
    return r
