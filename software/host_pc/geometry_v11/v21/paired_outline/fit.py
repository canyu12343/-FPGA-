"""Two-view rigid bundle. No dimensions, distances or turn angle as input.

Each already checked placement measures its own pose, stereo line samples
and raw surface disparities. Only H, major span and minor span are tied.
The optional fixed-centre branch is a diagnostic for a turntable.
"""
from dataclasses import dataclass

import numpy as np

from ...joint import lines
from ...panels import need
from ...v20 import aimed
from ...v20.registration.faces import Local
from .. import contour
from ..contour import Faces, Lean, pencils
from ..support_fit.kinematic import Pose


@dataclass(frozen=True,repr=False)
class View(Local):
    rig: Lean
    start: np.ndarray
    trace: pencils.Traces
    faces: Faces
    boundary: int
    order: np.ndarray
    weight2: np.ndarray

    @classmethod
    def read(cls, model, cam, chart, sigma, ev):
        pose = Pose.from_vertices(model['corners'])
        order = np.array([0,1,2] if pose.spans[1] >= pose.spans[2] else [0,2,1])
        need(pose.spans[order[1]] > 1.10*pose.spans[order[2]],'ambiguous_base_axes')
        rig = Lean.make(dict(cam),pose,chart.n,chart.h,sigma)
        start = rig.vector(pose)
        trace,meta = pencils.observe(ev.eyes,pose.xyz,cam,3.)
        patches = Faces.read(rig,start,*ev.observed)
        need(meta['boundary']>=4 and len(np.unique(patches.index))>=2,'weak_second_view')
        weight = trace.weight*np.where(trace.outer,1.,.85)
        return cls(rig,start,trace,patches,meta['boundary'],order,
                   np.r_[weight,3.*patches.weight,1.]**2)

    @property
    def shape(self):
        return self.rig.seed.spans[self.order]

    def residual(self,x):
        return np.r_[self.trace.distance(self.rig.projection(x))/.45,
                     self.faces.residual(self.rig,x)/self.rig.sigma,
                     self.rig.contact(x)/.7]

    def verify(self,x):
        p = self.rig.model(x)
        proj = self.rig.projection(x)
        movement = float(np.linalg.norm(proj-self.rig.projection(self.start),axis=-1).max())
        stats = dict(boundary=self.boundary,plane_count=len(np.unique(self.faces.index)),
                     edge75=float(np.percentile(abs(self.trace.distance(proj)),75)),
                     depth75=float(np.percentile(abs(self.faces.residual(self.rig,x)),75)),
                     seat=float(self.rig.contact(x)),total=movement)
        need(movement<6. and np.max(abs(np.log(p.spans/self.rig.seed.spans)))<np.log(1.10),
             'pair_outside_search')
        need(np.array_equal(lines.facing(p.xyz,self.rig.cam),
                            lines.facing(self.rig.seed.xyz,self.rig.cam)),'face_change')
        return contour.inspect(p,self.rig.cam,stats),stats


def compatible(a,b,pivot):
    cam = a.rig.cam
    need(a is not b and cam==b.rig.cam,'different_camera')
    need(abs(aimed.delta(a.rig.seed.xyz,b.rig.seed.xyz,cam))>=10.,'turn_too_small')
    need(np.max(abs(np.log(a.shape/b.shape)))<=np.log(1.16),'different_shape')
    if pivot:
        need(np.linalg.norm(a.start[:2]-b.start[:2])<4.
             and abs(a.start[5]-b.start[5])<.4,'pivot_moved')


def fit(a,b,*,pivot=False):
    """Independent centres unless a fixed pivot is requested explicitly.

    Normalise sizes to pixels at the mean inverse depth. Each view keeps
    its own local axis numbering. The base-axis ordering is self-inverse.
    The rotation and both eye positions in each camera remain free of
    any command angle or simulator pose.
    """
    compatible(a,b,pivot)
    baseline = a.rig.cam['baseline_mm']
    unit = .5*(a.start[5]+b.start[5])/baseline
    shape = np.sqrt(a.shape*b.shape)*unit
    def center(v):
        return v.start[[0,1,5]]
    if pivot:
        z = np.r_[shape,.5*(center(a)+center(b)),0.,0.]
        slots = ((3,4,5,6),(3,4,5,7))
    else:
        z = np.r_[shape,center(a),0.,center(b),0.]
        slots = ((3,4,5,6),(7,8,9,10))
    views = (a,b)
    def unpack(y):
        for view,(i,j,k,t) in zip(views,slots):
            sizes = y[view.order]*(y[k]/(unit*baseline))
            yield np.array([y[i],y[j],*sizes,y[k],y[t]])

    def r(y):
        return np.concatenate([v.residual(x) for v,x in zip(views,unpack(y))])
    w = np.r_[a.weight2,b.weight2]
    def loss(e):
        return float(w@np.log1p((e/2.)**2))
    step = np.full(len(z),.006)
    for _,_,k,_ in slots:
        step[k] = .0005
    directions = np.diag(step)
    residual = r(z)
    initial = loss(residual)
    damping = .002
    for _ in range(16):
        jac = np.stack([(r(z+d)-residual)/s for d,s in zip(directions,step)],1)
        scaled = jac.T*(w/(4.+residual**2))
        h = scaled@jac
        normal = np.maximum(np.diag(h),1.e-10)
        dz = np.linalg.solve(h+np.diag(normal*damping),-scaled@residual)
        need(np.isfinite(dz).all(),'singular_bundle')
        if np.linalg.norm(dz)<1.e-4:
            break
        trial = z+dz
        if (trial[1]>trial[2] and all(x[2:6].min()>0. and
                abs(x[6]*v.rig.orientation_step)<.35 for v,x in zip(views,unpack(trial)))):
            candidate = r(trial)
            if loss(candidate)<loss(residual):
                z,residual = trial,candidate
                damping = max(1.e-7,damping*.25)
                continue
        damping *= 10.
    need(z[1]>z[2],'ambiguous_solution')
    (one,stats1),(two,stats2) = [v.verify(x) for v,x in zip(views,unpack(z))]
    need(np.allclose(one.spans[a.order],two.spans[b.order],atol=1.e-7,rtol=0.),
         'bundle_dimension_mismatch')
    return (one,two),dict(initial=initial,loss=loss(residual),first=stats1,last=stats2)
