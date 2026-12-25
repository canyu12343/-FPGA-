"""Optical information about dimensions with camera pose eliminated per view.

Each accepted three-face or two-face observation contributes a local quadratic
in length, width and height. The Jacobian includes a separate translation and
rotation for each image burst. Those six coordinates are removed by an
orthogonal projection before combining observations. No correspondence
between camera-coordinate points in the successive captures is presumed.
"""
from dataclasses import dataclass
import numpy as np
from geometry_v11 import measure,field_corner
from geometry_v11.optics import projective as pg,native
from geometry_v11.panels import need
from geometry_v11.quality import replicate,slabs

I3=np.eye(3)


def order(pose):
    return np.array([1,2,0] if pose.side[1]>=pose.side[2] else [2,1,0])


def geometry(pose):
    """World translations in mm, yaw/pitch/roll as a local rotation vector,
    dimensions in mm. Unlike an optical scale, each dimension can be shared
    while the depth of the centre is eliminated independently per burst.
    """
    points=pose.points()
    offset=points-pose.center
    j=np.empty((8,3,9))
    j[:,:,:3]=I3
    j[:,:,3:6]=np.cross(I3[None,:,:],offset[:,None,:]).transpose(0,2,1)
    j[:,:,6:]=(pose.axes.T*pg.BITS[:,None,:])[:,:,order(pose)]
    da=np.cross(I3[None,:,:],pose.axes[:,None,:]).transpose(0,2,1)
    return points,j,da


def derivatives(system,pose):
    """Per-ray, per-stroke and common ground terms with robust units."""
    p,j,da=geometry(pose)
    uv,du=pg.optical(pose.cam,p,j)
    groups=[]
    for edges in system.groups:
        e,g=pg.strokes(edges,uv,du)
        inv=np.tile(1./edges.spread,2)/np.sqrt(len(system.groups))
        # Both eyes on an edge see the same underlying seam. Internal
        # samples, eye and extraction method stay in one resampling block.
        a,b=edges.edges.T
        block=np.tile(8*np.minimum(a,b)+np.maximum(a,b),2)
        groups.append((e.ravel(),g.reshape(-1,9),inv,.62,block))
    e,g=pg.native(pose,system.data,p,j,da)
    groups.append((e,g,system.data.inverse_sigma,.18,system.axis+64))
    e,g=pg.ground(system.chart,pose,p,j,da)
    groups.append((e,g,np.ones(4),2.,np.full(4,67)))
    e,g,w,c,block=zip(*groups,strict=True)
    scales=np.concatenate([np.full(len(a),q) for a,q in zip(e,c,strict=True)])
    return np.concatenate(e),np.vstack(g),np.concatenate(w),scales,np.concatenate(block)


def project(deriv,residual):
    """Schur complement via least squares, avoiding squared condition numbers."""
    need(deriv.shape==(len(residual),9) and np.isfinite(deriv).all() and
         np.isfinite(residual).all() and len(deriv)>12,"bad_derivatives")
    fixed,shared=deriv[:,:6],np.c_[deriv[:,6:],residual]
    divisor=np.linalg.norm(fixed,axis=0)
    need(divisor.min()>1.e-9,"missing_pose_support")
    normal=fixed/divisor
    nuisance,_,rank,_=np.linalg.lstsq(normal,shared,rcond=1.e-8)
    need(rank==6,"singular_pose")
    reduced=shared-normal@nuisance
    residual=reduced[:,3]
    matrix=reduced[:,:3]
    return matrix,residual


@dataclass(frozen=True)
class Profile:
    local: np.ndarray
    inverse: np.ndarray
    blocks: np.ndarray
    projection: float
    scale_term: float
    basis: np.ndarray=None
    def measured(self):return I3 if self.basis is None else self.basis
    def as_dict(self):
        return dict(local=self.local.tolist(),inverse=self.inverse.tolist(),
                    blocks=self.blocks.tolist(),projection=self.projection,scale_term=self.scale_term,
                    directions=self.measured().tolist())


def build(system,pose):
    r,j,w,s,block=derivatives(system,pose)
    need(np.all(w>0.) and np.all(s>0.) and np.count_nonzero(system.data.counts)>=1,
         "unsupported_face")
    irls=w/np.sqrt(np.hypot(1.,r/s))
    matrix,err=project(j*irls[:,None],r*irls)
    a=matrix.T@matrix
    # One observation can leave a side completely undetermined. Discard
    # those eigenvectors. A zero inverse along the missing direction must
    # NEVER become an observation of zero variance when assembling views.
    eigen,basis=np.linalg.eigh(a)
    good=eigen>max(1.e-7,1.e-7*eigen.max())
    need(good.sum()>=2,"insufficient_constraints")
    axes=basis[:,good]
    inv=(axes/eigen[good])@axes.T
    per_measurement=-(matrix@inv)*err[:,None]
    delta=per_measurement.sum(0)
    contribution=np.zeros((68,3))
    np.add.at(contribution,block,per_measurement)
    block_cov=contribution.T@contribution
    need(np.isfinite(block_cov).all() and np.max(abs(delta)/pose.side[order(pose)])<.08,
         "outside_basin")
    scale=pose.displacement()
    return Profile(delta,inv,block_cov,float(scale),float(scale/pose.cam["baseline_mm"]),axes)


def describe(raw,cam,model,ground):
    shape=replicate.Measurement.read(model,cam)
    profile=None
    reason=""
    try:
        need("normal" in ground,"no_local_floor")
        c=field_corner.Chart((ground["normal"],ground["height_mm"]),cam)
        ev=native.Evidence(raw)
        system=slabs.preparation(c,ev.eyes,*ev.observed,model,photometry=False)
        profile=build(system,system.seed)
    except measure.NUMERIC as exc:reason=str(exc)[:64]
    return shape,profile,reason


MODES=("median","mean","information","coupled","cluster")


def fit(visits,mode):
    """One local bundle update. Never return a new camera pose or live range."""
    need(mode in MODES,"unknown_comparison")
    shapes=[v[0] for v in visits]
    status=replicate.compare(shapes)
    need(status["ok"],status["reason"])
    dims=np.stack([a.spans for a in shapes])
    med=np.median(dims,axis=0)
    if mode=="median":return med
    if mode=="mean":return np.mean(dims,axis=0)
    need(all(v[1] is not None for v in visits),"incomplete_projection")
    matrix=[]
    obs=[]
    for (_,p,_),d in zip(visits,dims,strict=True):
        # Model systematic uncertainty within one observation. One
        # shared disparity offset scales all axes in the same direction.
        # These are engineering ablations, not probability guarantees.
        cov=p.inverse.copy()
        if mode=="cluster":cov+=p.blocks
        cov+=np.outer(d,d)*(.08*p.scale_term)**2
        cov+=I3*(.45*p.projection)**2
        need(np.isfinite(cov).all() and np.linalg.eigvalsh(cov).min()>0.,"bad_metric")
        u=p.measured()
        need(u.shape in ((3,2),(3,3)) and np.isfinite(u).all() and
             np.allclose(u.T@u,np.eye(u.shape[1])),"invalid_basis")
        matrix.append(u@np.linalg.solve(u.T@cov@u,u.T))
        obs.append(d if mode=="information" else d+p.local)
    need(np.linalg.cond(np.sum(matrix,0))<1.e6,"unobservable_triple")
    estimate=med.copy()
    for _ in range(6):
        weights=[]
        for h,d in zip(matrix,obs,strict=True):
            v=estimate-d
            weights.append(h/np.sqrt(1.+max(0.,v@h@v)/9.))
        total=np.sum(weights,0)
        need(np.linalg.cond(total)<1.e6,"unobservable_triple")
        estimate=np.linalg.solve(total,np.einsum("ijk,ik->j",weights,obs))
    need(np.isfinite(estimate).all() and estimate.min()>0. and estimate[0]>=estimate[1] and
         np.max(abs(estimate/med-1.))<.08,"inconsistent_fit")
    return estimate


def variants(visits):
    status=replicate.compare([v[0] for v in visits])
    if not status["ok"]:return dict(reason=status["reason"])
    predictions={}
    rejected={}
    for mode in MODES:
        try:predictions[mode]=fit(visits,mode).tolist()
        except measure.NUMERIC as e:rejected[mode]=str(e)[:63]
    return dict(predictions=predictions,unavailable=rejected)
