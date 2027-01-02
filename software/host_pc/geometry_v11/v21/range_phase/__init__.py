"""Profile an *observed* photometric disparity residual along the rig ray.

A fixed plane n·X=H changes its offset to H+beta*lever on translation or
dilation. At the very same left ray, d'=d*H/(H+beta*lever). A physical
scale correction and a range-only correction have different levers. Camera
principal-point offset must be removed before taking a disparity ratio.
No ground truth, pose metadata, target size or fresh-measurement authority.
"""
from dataclasses import dataclass

import numpy as np

from ...joint import lines
from ...panels import need, Rejected
from .. import face_phase
from ..support_fit.kinematic import Pose

ARMS = ('translate','dilate','concordant')


@dataclass(frozen=True)
class Plane:
    residual: float
    spread: float
    disparity: float
    dilation: float
    translation: float

    @classmethod
    def read(cls, face, pose, cam):
        need(face.trusted and face.visible and face.delta_d_px is not None
             and face.sigma_px is not None and face.sigma_px > 0., 'no_patch_consensus')
        samples = [p for p in face.patches if p.inlier]
        need(len(samples) >= 5 and len(samples) == face.n_inlier_patches,
             'unverified_support')
        d = np.array([p.d_model_px-cam['d_cx'] for p in samples])
        residual = np.array([p.delta_d_px for p in samples])
        need(min(d) > 0. and np.isfinite([d,residual]).all()
             and np.min(d+residual)>0., 'nonpositive_optical_depth')
        axis = pose.axes[face.axis]
        h = float(np.mean(pose.xyz[list(face.corner_indices)]@axis))
        need(abs(h) > .25, 'grazing_plane')
        mid = np.array([cam['baseline_mm']*.5,0.,0.])
        spread = max(1./64.,float(face.sigma_px),
                     float(1.4826*np.median(np.abs(residual-face.delta_d_px))))
        # The kinematic change is constant across the face in fractional
        # disparity, even when its absolute disparity varies with incidence.
        effective = float(np.median(d))
        delta = float(effective*np.median(residual/d))
        return cls(delta, spread, effective, 1.-float(mid@axis/h),
                   float((pose.center-mid)@axis/h))


def correction(planes, family):
    need(family in ARMS, 'unknown_correction')
    move = family == 'translate'
    samples = [(v.residual,v.spread,v.disparity,v.translation if move else v.dilation)
               for v in planes]
    need(samples, 'no_interior_texture')
    delta, spread, d, k = np.asarray(samples).T
    need(np.isfinite(samples).all() and min(spread) > 0. and min(d+delta)>0.,
         'bad_observation')
    good = np.abs(k)>.15
    need(good.any(),'missing_leverage')
    # One vote per plane. Project the photometric uncertainty onto motion
    # along the bearing. Within-face patches are not independent votes.
    a = k[good]*(d[good]+delta[good])
    votes = -delta[good]/a
    sigma = spread[good]/abs(a)
    if family=='concordant':
        need(len(votes)>=2 and (min(votes)>0. or max(votes)<0.),
             'need_second_direction')
        need(np.ptp(votes) <= 3.*np.linalg.norm(sigma),'scale_conflict')
        # Only the common portion of the two displacements is supported.
        step = np.sign(votes[0])*min(abs(votes))
    else:
        step = np.median(votes)
        for _ in range(6):
            weight = 1./np.hypot(sigma,votes-step)**2
            step = float(weight@votes/weight.sum())
    need(np.isfinite(step) and abs(step) <= .08, 'unstable_scale')
    return float(step)


def apply(base, cam, step, family):
    need(family in ARMS and abs(step) <= .08, 'unstable_scale')
    mid = np.array([cam['baseline_mm']*.5,0.,0.])
    size = base.spans if family=='translate' else base.spans*(1.+step)
    pose = Pose(base.center+step*(base.center-mid),base.axes,size)
    need(pose.xyz[:,2].min()>0. and
         np.array_equal(lines.facing(pose.xyz,cam),lines.facing(base.xyz,cam)),
         'changed_faces')
    delta = cam['baseline_mm']*cam['fx']*(1./pose.xyz[:,2]-1./base.xyz[:,2])
    need(np.max(abs(delta))<=.75, 'native_disagreement')
    old = lines.projection(base.xyz,cam)
    new = lines.projection(pose.xyz,cam)
    need(np.linalg.norm(new-old,axis=-1).max() <= 4., 'projection_disagreement')
    return pose


def variants(base, cam, eyes):
    observations = face_phase.observe(base.xyz,cam,eyes,return_patches=True)
    planes = [Plane.read(v,base,cam) for v in observations if v.trusted]
    measured = dict(planes=len(planes), visible=sum(bool(v.visible) for v in observations))
    proposals = dict.fromkeys(ARMS)
    for name in ARMS:
        try:
            step = correction(planes,name)
            proposals[name] = apply(base,cam,step,name)
            measured[name] = step
        except Rejected as exc:
            measured[name] = str(exc)
    return proposals,measured


def compare(model, state, cam):
    return variants(Pose.from_vertices(model['corners']),cam,state.evidence.eyes)
