"""Rigid parcel remeasurement with independent orientation and distance per shot.

The geometric observations of a completed shot are condensed to a small
matrix. Only dimensions are shared. No frame identifiers, object identity,
reference sizes, labels, motion assumptions or acquisition order in the fit.
"""
from dataclasses import dataclass
import numpy as np
import cv2
from .. import field_corner,measure
from ..panels import need
from ..optics import native,projective as pg
from ..joint import lines
from . import static_review,slabs,visibility


def normal_equations(sys,pose):
    """Parameters in the order local centre, three log spans, small rotation.
    Positions use the projected size of a single pixel in this particular shot.
    """
    order=np.array([1,2,0] if pose.side[1]>=pose.side[2] else [2,1,0])
    e,j,w,s=sys.jac(pose,1.,0.)
    orient=[]
    for axis in np.eye(3):
        def residual(step):
            axes=pose.axes@cv2.Rodrigues(step*axis)[0].T
            return sys.jac(pg.Pose(pose.center,axes,pose.side,pose.cam),1.,0.)[0]
        orient.append((residual(1.e-6)-residual(-1.e-6))/(2.e-6))
    extent=.5*(j[:,3:]-j[:,:3])*(pose.side/sys.scale)
    jac=np.column_stack([j[:,:3]+j[:,3:],extent[:,order],*orient])
    t=w*w/np.hypot(1.,e/s)
    # Group stereo observations of the same physical edge. A hundred
    # samples on one line do not give a hundred independent bias estimates.
    codes=[]
    for group in sys.groups:
        codes.extend(np.tile(group.edges@np.array([8,1]),2))
    codes.extend(sys.axis+64)
    codes.append(67)
    need(len(codes)==len(e),"normal_matrix_version")
    score=np.zeros((68,9))
    np.add.at(score,codes,(e*t)[:,None]*jac)
    h=(jac.T*t)@jac
    # The floor is a measured orientation, and this leg is shared
    # across shots only through the shape. Include its two tangent modes.
    up=pose.axes[0]
    h[6:,6:]+=(np.eye(3)-np.outer(up,up))/.008**2
    need(np.isfinite(h).all() and np.linalg.cond(h)<1.e12,"degenerate_orientation")
    return order,h,score


@dataclass(frozen=True)
class View:
    pose: pg.Pose
    order: np.ndarray
    method: str
    scale: float
    covariance: np.ndarray
    jacobian: np.ndarray

    @classmethod
    def make(cls,sys,pose,spread=True):
        order,h,score=normal_equations(sys,pose)
        cov=np.linalg.inv(h)
        if spread:
            impact=score@cov
            cov=cov+impact.T@impact
        # A conditional update can move each individual camera-relative
        # centre and attitude. Never combine image coordinates across poses.
        marginal=cov[3:6,3:6]
        need(np.linalg.eigvalsh(marginal).min()>0.,"singular_span")
        slope=cov[:,3:6]@np.linalg.inv(marginal)
        return cls(pose,order,sys.method,sys.scale,marginal,slope)

    @property
    def size(self):
        return self.pose.side[self.order]

    def realize(self,log_size):
        delta=self.jacobian@(log_size-np.log(self.size))
        p=self.pose
        axes=p.axes@cv2.Rodrigues(delta[6:])[0].T
        center=p.center+(delta[:3]@p.axes)*self.scale
        dims=np.exp(log_size)
        updated=pg.Pose(center,axes,dims[np.argsort(self.order)],p.cam)
        corners=updated.points()
        model=measure.geometry(dims,corners,p.cam)
        shift=np.linalg.norm(lines.projection(corners,p.cam)-lines.projection(p.points(),p.cam),axis=2)
        need(np.allclose(model["dims"],dims),"axes_interchanged")
        return dict(model,method=self.method,shift=float(shift.max()),
                    turn_deg=float(np.rad2deg(np.linalg.norm(delta[6:]))))


def inspect(raw,cam,plane,initial):
    """Rebuild the same observations as the six-plane approval route."""
    visibility.check(raw,cam,initial)
    chart=field_corner.Chart((plane["normal"],plane["height_mm"]),cam)
    evidence=native.Evidence(raw)
    sys=slabs.preparation(chart,evidence.eyes,*evidence.observed,initial,photometry=False)
    try:final,_=static_review.evaluate(sys)
    except measure.NUMERIC:final=initial
    visibility.check(raw,cam,final)
    pose=pg.Pose.read(final["corners"],cam)
    return sys,pose


def common(views):
    """Precision in log side space with centre and orientation eliminated."""
    need(2<=len(views)<=8,"invalid_view_count")
    estimates=np.stack([np.log(v.size) for v in views])
    need(np.isfinite(estimates).all() and np.ptp(estimates,axis=0).max()<=np.log(1.15),
         "incompatible_observations")
    info=np.stack([np.linalg.inv(v.covariance) for v in views])
    h=info.sum(0)
    rhs=np.einsum("ijk,ik->j",info,estimates)
    x=np.linalg.solve(h,rhs)
    need(np.max(abs(x-estimates))<=np.log(1.10) and x[0]>=x[1],"inconsistent_spans")
    out=[v.realize(x) for v in views]
    need(max(item["shift"] for item in out)<=5. and
         max(item["turn_deg"] for item in out)<=5.,"projection_changed")
    dims=np.exp(x)
    need(all(np.allclose(it["dims"],dims) for it in out),"shared_size")
    return out
