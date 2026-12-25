"""Three visible edges fit in calibrated stereo, with a flat-object veto.

The operator nominates the common end of a vertical and two ground-parallel
edges, followed by the two horizontal neighbours and the vertical neighbour.
The nominal clicks are an initializer, never an independent stereo sensor.
"""
import numpy as np
from scipy.optimize import least_squares
from .. import measure,burst
from ..joint import lines,bundle
from ..optics import native,support
from ..panels import need
from ..quality import silhouette,solid_evidence,visibility
from . import guide_rays as rays


def scene(frames,cam):
    need(len(frames)==8,"eight_native_frames_required")
    motion=burst.check([(r["raw_left"].copy(),r["raw_right"].copy()) for r in frames])
    need(motion<=1.,"moved_surface")
    ev=native.Evidence(frames)
    c,info=support.fit(ev,cam,motion)
    return c,ev


def flat_cost(pts,v,cam):
    """Challenge the cuboid with a tilted, unbounded single plane in disparity."""
    f=pts.ray[:,3].astype(int)
    used=np.flatnonzero(np.asarray(pts.counts)>=4)
    need(len(used)>=2,"guide_insufficient_depth")
    select=np.isin(f,used)
    pred=pts.error(v,cam)
    design,obs=pts.ray[select,:3],pts.code[select]
    tier=np.asarray(pts.counts)[f[select]]
    weight=1./np.sqrt(tier)
    w=weight.copy()
    for _ in range(6):
        plane,_,rank,_=np.linalg.lstsq(design*w[:,None],obs*w,rcond=None)
        need(rank==3,"guide_flat_rank")
        err=design@plane-obs
        w=weight/np.hypot(1.,err/.26)
    m=f[select]
    gains=[]
    errors=[]
    for b in used:
        index=m==b
        e=float(np.median(abs(pred[f==b])))
        errors.append(e)
        gains.append(float(np.median(abs(err[index]))-e))
    return dict(faces=used.tolist(),residual=errors,delta=gains,advantage=float(np.mean(gains)))


def adjust(c,ev,points,ids,initial):
    local=bundle.Local(c,initial)
    limits=np.r_[9.,9.,min(.92,.13*local.center[2]/local.delta),
                  np.repeat(.24*local.width,3),np.minimum(local.sizes*.42/local.scale,25.)]
    v=initial
    val=np.zeros(9)
    for k,r in enumerate((6.,3.5,2.5)):
        edges=silhouette.paired(ev.eyes,v,c.cam,r)
        tiles=bundle.quantized_observations(c.cam,v,*ev.observed)
        need(np.count_nonzero(tiles.counts)>=2,"guide_insufficient_depth")
        def residual(d):
            box=local.model(d)
            uv=lines.projection(box,c.cam)
            # Last update only uses the image content, metric interior and
            # the support/conditioning constraints. Clicks stop pulling.
            opt=edges.distance(uv)/edges.spread
            depth=tiles.error(box,c.cam)*tiles.inverse_sigma
            q=local.prior(d,box)
            taps=(uv[0,ids]-points)/(2.5 if k==0 else 4.)
            return np.concatenate([opt.ravel(),depth,q,taps.ravel() if k<2 else q[:0]])
        fit=least_squares(residual,val,loss="soft_l1",bounds=(-limits,limits),f_scale=.95,
                          max_nfev=32,x_scale="jac",ftol=1.e-5,xtol=1.e-5)
        need(fit.success and not fit.active_mask.any(),"guide_limit")
        val=fit.x
        v=local.model(val)
    return v


def evidence(c,ev,v,points,ids,report):
    cam=c.cam
    uv=lines.projection(v,cam)
    need(np.all(uv>=5.) and np.all(uv<=[634.,474.]),"guide_clipped")
    shift=np.linalg.norm(uv[0,ids]-points,axis=1)
    need(max(shift)<=9. and np.mean(shift)<5.,"guide_moved")
    sizes=lines.basis(v)[1]
    model=measure.geometry(sizes[[1,2,0]],v,cam)
    lines_seen=silhouette.paired(ev.eyes,v,cam,2.5)
    dist=np.max(abs(lines_seen.distance(uv)),axis=0)
    groups={}
    for edge in np.unique(lines_seen.edges,axis=0):
        keep=np.all(lines_seen.edges==edge,axis=1)
        if np.median(dist[keep])<1.4:
            groups[tuple(map(int,edge))]=int(keep.sum())
    count=[sum(1 for i,j in groups if i^j==bit) for bit in (1,2,4)]
    anchors=[any((i^j)==int(bit) and int(ids[0]) in (i,j) for i,j in groups)
             for bit in (1,2,4)]
    pts=bundle.quantized_observations(cam,v,*ev.observed)
    info=flat_cost(pts,v,cam)
    report.update(probe=info,lines=count,anchored=anchors,displacement_px=shift.tolist(),
                  pixel_error=float(np.median(dist)),tiles=list(pts.counts))
    need(min(count)>0 and len(groups)>=5 and sum(anchors)>=2
         and report["pixel_error"]<1.1,"guide_unconfirmed_edges")
    need(max(info["residual"])<.36,"guide_surface_error")
    need(info["advantage"]>2./64.,"guide_sheet")
    model["method"]="facets" if min(pts.counts[1:])>=4 else "top"
    solid_evidence.check(model,cam,ev.eyes,ev.observed)
    return model


def compute(frames,c,ev,marks,report):
    points,ids=rays.clicks(marks)
    origin,score=rays.choose(c,ev,points,ids)
    report.update(score,indices=ids.tolist())
    v=adjust(c,ev,points,ids,origin)
    box=evidence(c,ev,v,points,ids,report)
    visibility.check(frames,c.cam,box)
    return box


def measure_corner(frames,cam,marks):
    rays.clicks(marks)
    c,ev=scene(frames,cam)
    report={}
    result=compute(frames,c,ev,marks,report)
    return dict(result,guided=True,automatic=False,proof=report)
