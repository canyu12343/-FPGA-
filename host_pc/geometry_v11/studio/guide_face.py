"""Dimension a selected visible rectangle. Never infer the hidden thickness.

A printed rectangle and the outer face of an object are both legitimate
targets for a local ruler. This module does not classify or identify the
object. It only accepts a finite region with four *measured* edges.
"""
from types import SimpleNamespace
import numpy as np
from udp_contest_v9 import reliable
from .. import panels as p,burst
from ..panels import need
from ..optics import native
from ..field_lab import panel
from . import chart_contact,chart_search,guide_outline


SIGNS=np.array([[-1.,-1.],[1.,-1.],[1.,1.],[-1.,1.]])


def clicks(xy):
    v=np.asarray(xy,float)
    need(v.shape==(4,2) and np.isfinite(v).all() and
         (v>=3.).all() and (v<=[636.,476.]).all(),"guide_pixels")
    a=np.roll(v,-1,axis=0)-v
    need(min(np.linalg.norm(a,axis=1))>=18.,"guide_short")
    adjacent=np.roll(a,-1,axis=0)
    cross=a[:,0]*adjacent[:,1]-a[:,1]*adjacent[:,0]
    need(min(cross)>120.,"guide_order")
    return v


def grid(poly):
    x=np.linspace(.095,.905,48)[None,:,None]
    y=np.linspace(.095,.905,36)[:,None,None]
    uv=(1.-y)*((1.-x)*poly[0]+x*poly[1])+y*((1.-x)*poly[3]+x*poly[2])
    points=np.unique(np.rint(uv.reshape(-1,2)).astype(int),axis=0)
    need((points>=1).all() and (points<=[638,478]).all(),"guide_clipped")
    return points


def plane(poly,cam,observed):
    uv=grid(poly)
    q,valid=observed
    x,y=uv.T
    exists=valid[y,x]&(q[y,x]>=96)&(q[y,x]<6144)
    need(np.count_nonzero(exists)>=55,"guide_sparse_rectangle")
    rays=p.rays(uv,cam)
    d=q[y,x].astype(float)/64.
    n,off,sigma=p.pencil(np.c_[uv[exists],d[exists]],cam)
    need(sigma<.32,"guide_plane_sigma")
    expected=cam["fx"]*cam["baseline_mm"]*(rays@n)/off+cam["d_cx"]
    residual=d-expected
    good=exists&(abs(residual)<max(.38,3.*sigma))
    need(good.sum()>.76*exists.sum() and (residual[exists]>.9).mean()<.055,"guide_not_flat")
    # Verify coverage in *physical* quadrants as well as absolute count.
    corner=p.rays(poly,cam)
    need(min(corner@n)>.15,"guide_grazing")
    xyz=corner*(off/(corner@n))[:,None]
    center=xyz.mean(0)
    x=p.unit(SIGNS[:,0]@xyz)
    y=np.cross(n,x)
    basis=np.column_stack([x,y])
    patch=SimpleNamespace(center=center,basis=basis,scale=center[2]/cam["fx"])
    local=(xyz-center)@basis/patch.scale
    half=(local*SIGNS).mean(0)
    need(min(half)>8.,"guide_short")
    spot=rays[good]*(off/(rays[good]@n))[:,None]
    projected=(spot-center)@basis
    sectors=(projected[:,0]>0).astype(int)+2*(projected[:,1]>0)
    need(min(np.bincount(sectors,minlength=4))>=5,"guide_quarters")
    return patch,half,n,off,float(sigma),int(good.sum())


def fit(cam,ev,request):
    poly=request
    for radius in (6.,3.5):
        chart,half,n,off,sigma,count=plane(poly,cam,ev.observed)
        change=[panel.scan(ev.eyes,cam,chart,np.eye(2),-half,half,ax,s,radius)
                for ax,s in ((0,-1),(0,1),(1,-1),(1,1))]
        impacts,rot,weights,contrast=np.array(change).T
        phi=np.average(rot,weights=weights)
        need(abs(phi)<.105 and max(abs(rot-phi))<.12,"guide_not_rectangular")
        l,r,t,b=impacts
        need(min(r-l,b-t)>17.,"guide_short")
        local=np.array([[l,t],[r,t],[r,b],[l,b]])
        center=local.mean(0)
        corners=chart.center+chart.scale*(center+(local-center)@p.rotate(phi).T)@chart.basis.T
        poly=p.project(corners,cam)
        right=p.project(corners,cam,1)
        need(all((pts>=4.).all() and (pts<=[635.,475.]).all()
                 for pts in (poly,right)),"guide_clipped")
        delta=np.linalg.norm(poly-request,axis=1)
        need(max(delta)<8.5 and np.mean(delta)<5.5,"guide_moved")
    return dict(left=poly.tolist(),right=right.tolist(),corners=corners.tolist(),
        xyz=corners.mean(0).tolist(),observed=[(r-l)*chart.scale,(b-t)*chart.scale],
        shift=delta.tolist(),sample_count=count,sigma_px=sigma,normal=n.tolist(),
        offset=float(off),strength=contrast.tolist(),thickness_observed=False)


def interior(poly,rel,q,c):
    """A nearer occluder may cross a sparsely measured painted surface.

    Only the chosen quadrilateral belongs to a local ruler. Outside that
    polygon another face of a cuboid, the table, or unrelated clutter are
    legitimate. Discontinuities at the actual boundary are tested separately.
    """
    t=np.linspace(.04,.96,43)
    a=poly[:,None,:]*(1.-t[:,None])+np.roll(poly,-1,axis=0)[:,None,:]*t[:,None]
    xy=(1.-t[:,None,None])*a[0]+t[:,None,None]*a[2,::-1]
    x,y=np.rint(xy).astype(int).transpose(2,0,1)
    pred=rel[0]*x+rel[1]*y+rel[2]
    d=q[y,x]*(1./64.)
    flags=c[y,x]
    cover=((flags&18)==2)&(d<96.)&(d>pred+np.maximum(.90,.075*pred))
    if not cover.any():return
    for rail,conf,disp in [(cover,flags,d),(cover.T,flags.T,d.T)]:
        need(not chart_contact.blocked(rail,conf,disp,0.),"nearer_layer")


def validate(frames,cam,face):
    # Verify the two end frames independently with their original flags.
    # A closer strip just beyond the bottom can simulate a contour.
    poly=np.asarray(face["left"])
    rel=chart_search.coeff(cam,np.asarray(face["normal"]),face["offset"])
    for f in (frames[0],frames[-1]):
        need(not guide_outline.blocked(poly,rel,f["disp_q"],f["conf"]),"closer_border")
        interior(poly,rel,f["disp_q"],f["conf"])
    uv=grid(poly)
    x,y=uv.T
    rays=p.rays(uv,cam)
    d=cam["fx"]*cam["baseline_mm"]*(rays@face["normal"])/face["offset"]+cam["d_cx"]
    errors=[]
    for f in frames:
        q,conf=f["disp_q"][y,x],f["conf"][y,x]
        good=reliable(q,conf)
        residual=abs(q[good].astype(float)/64.-d[good])
        ok=len(residual)>=38 and (residual<.5).mean()>.7 and np.median(residual)<.31
        errors.append(float(np.median(residual)) if ok else None)
    need(errors[-1] is not None and errors.count(None)<=2,"guide_unstable")
    face["verified_frames"]=8-errors.count(None)
    face["last_error_px"]=errors[-1]


def measure_face(frames,cam,points):
    request=clicks(points)
    need(len(frames)==8,"eight_native_frames_required")
    drift=burst.check([(r["raw_left"].copy(),r["raw_right"].copy()) for r in frames])
    need(drift<=1.,"moved_surface")
    ev=native.Evidence(frames)
    out=fit(cam,ev,request)
    validate(frames,cam,out)
    return dict(out,guided=True,automatic=False,accuracy_verified=False)
