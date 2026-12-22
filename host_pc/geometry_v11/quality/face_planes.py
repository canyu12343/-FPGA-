"""Recover cuboid orientation from the slopes of native disparity planes.

Each face has its own unknown distance. Project that nuisance parameter out
before fitting the rigid rotation. In particular, changing a boundary does
not create a vote for a change of orientation. No nominal size or range.
"""
from dataclasses import dataclass
import numpy as np
import cv2
from ..panels import need
from ..optics import projective as pg
from ..joint import lines
from . import slabs


@dataclass(frozen=True)
class Patch:
    k: int
    rays: np.ndarray
    observations: np.ndarray
    sigma: float
    weight: float

    def linearize(self, normal):
        """Variable projection in one plane. Scale is fB/plane_offset."""
        projected=self.rays@normal
        code=self.observations
        need(np.isfinite(projected).all() and abs(projected).min()>.01 and
             (np.sign(projected)==np.sign(projected[0])).all(),"edge_on_face")
        c=np.median(code/projected)
        for _ in range(6):
            d=c*projected-code
            w=1./np.hypot(1.,d/self.sigma)
            a=projected*w
            norm=a@projected
            c=(a@code)/norm
        d=c*projected-code
        j=np.cross(normal,self.rays)*c
        # Schur complement of the 1x1 nuisance block.
        tangent=j-projected[:,None]*(a@j/norm)[None]
        return d,tangent,w*self.weight**2, c


def observations(system):
    faces=[]
    for k in range(3):
        use=system.axis==k
        if use.sum()<5:continue
        rays=system.data.ray[use,:3]
        q=system.data.code[use]
        normals=system.seed.axes[k]
        value=rays@normals
        if abs(value).min()<.02:continue
        residual=q-value*np.median(q/value)
        sigma=np.clip(1.4826*np.median(abs(residual)),.035,.22)
        w=system.data.inverse_sigma[use]
        faces.append(Patch(k,rays,q,float(sigma),float(np.median(w))))
    need(len(faces)>=2,"insufficient_surfaces")
    return faces


def tilt(faces,seed,*,yaw=False,normal=None,free=False):
    start=seed.axes
    axes=start.copy()
    angle=np.zeros(3)
    sub=start[0,:,None] if yaw else np.eye(3)
    for iteration in range(9):
        reg=np.eye(3)/(.05 if free else .018)**2
        h=reg.copy()
        g=reg@angle
        loss=0.
        for p in faces:
            d,j,w,c=p.linearize(axes[p.k])
            h+=(j.T*w)@j
            g+=j.T@(w*d)
            loss+=np.sum(p.weight**2*p.sigma**2*(np.hypot(1.,d/p.sigma)-1.))
        if iteration==0:first=float(loss)
        if normal is not None:
            jac=np.cross(np.eye(3),axes[0]).T
            e=axes[0]-normal
            scale=1./(.008**2*np.hypot(1.,np.linalg.norm(e)/.008))
            h+=jac.T@jac*scale
            g+=jac.T@e*scale
        step=-sub@np.linalg.solve(sub.T@h@sub,sub.T@g)
        need(np.linalg.norm(step)<.10 and np.isfinite(step).all(),"large_step")
        if np.linalg.norm(step)<2.e-7:break
        axes=axes@cv2.Rodrigues(step)[0].T
        angle+=step
    need(np.isfinite(axes).all() and np.linalg.norm(angle)<.12,"unstable_fit")
    report=dict(turn=np.degrees(angle).tolist(),observed=[p.k for p in faces],
                loss=[first,float(loss)],sensitivity=np.sqrt(np.diag(np.linalg.inv(h))).tolist())
    return axes,report


def solve(system,*,yaw=False,up=False,free=False):
    before=system.seed
    faces=observations(system)
    axes,info=tilt(faces,before,yaw=yaw,normal=system.chart.n if up else None,free=free)
    s=pg.Pose(before.center.copy(),axes,before.side.copy(),before.cam)
    trial=slabs.System(system.chart,s,system.data,system.groups,
                       system.delta,system.report,system.method)
    trial.before=system.before
    out=trial.solve()
    pose=pg.Pose.read(out["corners"],before.cam)
    need((lines.facing(before.points(),before.cam)==lines.facing(pose.points(),before.cam)).all(),
         "visibility_changed")
    need(abs(np.log(pose.side/before.side)).max()<=np.log(1.09) and
         out["shift"]<=4. and out["native_px"]<=.28,"unsupported_change")
    return dict(out,angle_fit=info)


def face_heights(seed,system):
    """Independent height controls from the fitted floor and raw interior.
    Only a visible, directly measured lid can contribute. Signs are in mm.
    """
    chart=system.chart
    q=system.data.code
    rays=system.data.ray[:,:3]
    xyz=rays*(chart.F*chart.B/q[:,None])
    level=xyz@chart.n+chart.h
    foot=seed.points()[::2]@chart.n+chart.h
    head=seed.points()[1::2]@chart.n+chart.h
    d=level[system.axis==0]
    return dict(ground=foot.tolist(),top=head.tolist(),tiles=system.data.counts,
                tilt_deg=float(np.rad2deg(np.arccos(np.clip(seed.axes[0]@chart.n,-1.,1.)))),
                roof=np.percentile(d,[10,50,90]).tolist() if len(d) else None)
