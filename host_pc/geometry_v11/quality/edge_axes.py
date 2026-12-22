"""Estimate three orthogonal directions from line pencils before fitting spans.

Each image line defines a plane through the respective optical centre.
The corresponding world edge is orthogonal to the plane normal. This
constraint is independent of the centre or lengths of the object. A pair of
parallel lines may share a vanishing point at infinity. No dehomogenization
of that point is required. Translation and support offsets are solved later.
"""
import numpy as np
import cv2
from dataclasses import dataclass
from ..panels import need
from .. import measure
from ..joint import lines
from ..optics import projective as pg
from . import slabs


def pencil(v,c,mass):
    """Orthogonal line fit with a robust centre and a finite lever arm.
    Coordinates are expressed in calibrated square pixels relative to the
    principal point, so the two image axes may have unequal focal lengths.
    """
    p=np.asarray(v,float)
    w0=np.asarray(mass,float)
    need(p.shape==(len(w0),2) and len(p)>=8 and np.min(w0)>0.,"short_line")
    w=w0.copy()
    for _ in range(5):
        center=w@p/w.sum()
        off=p-center
        eig,b=np.linalg.eigh((off.T*w)@off/w.sum())
        normal=b[:,0]
        residual=off@normal
        w=w0/np.hypot(1.,residual/.48)
    t=off@b[:,1]
    central=abs(residual)<1.
    need(central.sum()>=8 and eig[1]>16. and np.ptp(t[central])>=14.,"insufficient_span")
    # Prefer full-length evidence over the derivative of a short lid.
    spread=max(.30,1.4826*np.median(abs(residual)))
    length=np.sqrt(eig[1])
    # Independent information saturates at the number of optical windows.
    information=np.sqrt(min(15.,length*np.sqrt(12.)/8.,central.sum()))
    ray_normal=np.r_[normal,-np.dot(center,normal)/c]
    ray_normal/=np.linalg.norm(ray_normal)
    return ray_normal,spread/information/length


@dataclass(frozen=True)
class Constraints:
    normals: np.ndarray
    axis: np.ndarray
    sigma: np.ndarray
    edge: np.ndarray
    eye: np.ndarray


def observe(system):
    cam=system.chart.cam
    p=cam["fx"]
    rows=[]
    for group in system.groups:
        for a,b in np.unique(group.edges,axis=0):
            idx=np.flatnonzero((group.edges==[a,b]).all(1))
            axis={1:0,2:1,4:2}[int(a^b)]
            if len(idx)<8:continue
            pair=[]
            for eye in (0,1):
                xy=group.target[eye,idx]-[cam["cx"]-eye*cam["d_cx"],cam["cy"]]
                xy=xy*[1.,p/cam["fy"]]
                try:
                    n,s=pencil(xy,p,group.spread[idx]**-2)
                except measure.NUMERIC:
                    break
                pair.append((n,axis,s,8*a+b,eye))
            if len(pair)==2:rows.extend(pair)
    need(rows,"no_paired_lines")
    n,j,s,key,eye=[np.asarray(k) for k in zip(*rows,strict=True)]
    # Repeated measurements of a physical line, including two detectors and
    # two eyes, are strongly coupled. All share one finite information budget.
    _,index,count=np.unique(key,return_inverse=True,return_counts=True)
    need(len(count)>=3 and len(np.unique(j))>=2,"inadequate_directions")
    return Constraints(n,j,s*np.sqrt(count[index]),key,eye)


def orient(constraints,seed,*,floor=None,upright=False,drop=None):
    """IRLS on SO(3). For yaw-only operation rotate around the measured upright."""
    keep=np.ones(len(constraints.axis),bool)
    if drop is not None:keep&=constraints.edge!=drop
    direction=constraints.axis[keep]
    n,sigma=constraints.normals[keep],constraints.sigma[keep]
    need(len(direction)>=4,"few_edges")
    axes=seed.axes.copy()
    h=axes[0].copy()
    transform=h[:,None] if upright else np.eye(3)
    angle=np.zeros(3)
    def robust(values,indices):
        return np.sum((np.hypot(1.,values/indices)-1.))
    before=robust(np.sum(axes[direction]*n,axis=1),sigma)
    for _ in range(10):
        selected=axes[direction]
        e=np.sum(selected*n,axis=1)
        j=np.cross(selected,n)
        w=1./(sigma**2*np.hypot(1.,e/sigma))
        # Preserve weakly observed rotation modes of the earlier stereo fit.
        prior=np.eye(3)/.04**2
        lhs=(j.T*w)@j+prior
        rhs=-(j.T*w)@e-prior@angle
        if floor is not None:
            g=np.cross(np.eye(3),axes[0]).T
            error=axes[0]-floor
            weight=1./(.008**2*np.hypot(1.,np.linalg.norm(error)/.008))
            lhs+=weight*g.T@g
            rhs-=weight*g.T@error
        step=transform@np.linalg.solve(transform.T@lhs@transform,transform.T@rhs)
        need(np.all(np.isfinite(step)) and np.linalg.norm(step)<.15,"large_orientation")
        axes=axes@cv2.Rodrigues(step)[0].T
        angle+=step
        if np.linalg.norm(step)<1.e-7:break
    final=robust(np.sum(axes[direction]*n,axis=1),sigma)
    need(np.allclose(axes@axes.T,np.eye(3),atol=1.e-6),"nonorthogonal_frame")
    return axes,dict(angles_deg=np.rad2deg(angle).tolist(),edges=len(set(constraints.edge[keep])),
                     initial=float(before),residual=float(final))


def solve(system,observation,*,lock_up=False,level=False,drop=None):
    base=system.seed
    axes,trace=orient(observation,base,floor=system.chart.n if level else None,upright=lock_up,drop=drop)
    seed=pg.Pose(base.center,axes,base.side,base.cam)
    updated=slabs.System(system.chart,seed,system.data,system.groups,system.delta,system.report,system.method)
    # Measure maximum image displacement relative to the actual input
    # orientation, including the alignment and the subsequent offset solve.
    updated.before=system.before
    trial=updated.solve()
    delta=np.log(pg.Pose.read(trial["corners"],seed.cam).side/base.side)
    need(abs(delta).max()<=np.log(1.12) and trial["shift"]<6.,"changed_topology")
    return dict(trial,orientation=trace)


def jackknife(system,obs):
    """Omit one entire physical edge at a time in both eyes. Only its
    orientation vote is removed. This is a leverage test, not an error bar.
    """
    estimates=[]
    for key in np.unique(obs.edge):
        try:estimates.append(solve(system,obs,drop=key))
        except measure.NUMERIC:continue
    need(len(estimates)>=3,"few_variants")
    dims=np.asarray([s["dims"] for s in estimates])
    span=np.ptp(dims,axis=0)
    middle=np.median(np.log(dims),axis=0)
    index=int(np.linalg.norm(np.log(dims)-middle,axis=1).argmin())
    return dict(estimates[index],observation_span_mm=span.tolist())
