"""Size and pose after a second or third *independently* observed stop.

No external dimensions, privileged start distance, or per-case choice of
method. The caller must check continuity, identity and all native pixels.
"""
from dataclasses import dataclass
import cv2
import numpy as np

from ... import measure
from ...joint import bundle, lines
from ...optics import projective
from ...panels import need
from ...v20 import face_information
from ...v20.registration import gram, leverage
from .. import three_stop, transfer
from ..support_fit.kinematic import Pose

ARMS = ('panel', 'product', 'motion', 'coupled')
ONES = np.ones(3)
LIMIT = np.log(1.18)


def restore_volume(log_dims, precision, log_volume):
    """Closest panel estimate with the independently profiled log product.

    Both summaries came from the same rays. Do not count the second as a
    second batch of observations. Apply the scalar equality in the metric
    of the original *directional* precision, keeping rigid axes consistent.
    """
    x = np.asarray(log_dims, float)
    p = np.asarray(precision, float)
    need(x.shape == (3,) and np.isfinite(x).all() and np.isfinite(log_volume)
         and p.shape == (3,3) and np.isfinite(p).all()
         and np.allclose(p,p.T,rtol=1.e-9,atol=1.e-8)
         and np.linalg.eigvalsh(p).min()>0., 'invalid_volume_information')
    c = np.linalg.solve(p,ONES)
    return x + c*((log_volume-x.sum()) / c.sum())


def aggregate(snapshots):
    """All stops are declared in observed order, current one last."""
    need(len(snapshots) in (2,3) and len(set(map(id,snapshots)))==len(snapshots),
         'different_stops_required')
    ordered = [s.checked() for s in reversed(snapshots)]
    panels = [s.panel for s in ordered]
    slopes = [s.slope for s in ordered]
    need(all(len(set(map(id,collection)))==len(ordered) for collection in (panels,slopes)),
         'duplicate_information')
    dims = leverage.solve(panels,'novelty')
    precision = panels[0].p.copy()
    for peer in panels[1:]:
        precision += leverage.excess(panels[0].p,peer.p)
    product = None
    try:
        other = leverage.solve(slopes,'novelty')
        y = restore_volume(np.log(dims),precision,np.sum(np.log(other)))
        need(np.max(abs(y-np.log(panels[0].spans))) < LIMIT
             and y[0] >= y[1], 'product_incompatible')
        product = np.exp(y)
    except measure.NUMERIC:
        pass
    return dims, product


@dataclass(frozen=True)
class Sensitivity:
    """Minimise original stereo and Q6 *prediction changes* for given spans.

    Physical coordinates are two small image translations, inverse-depth
    translation, rotation vector in radians, then three log lengths. After
    solving the first six columns, apply exact dimensions and rigid rotation
    and recheck the two camera projections. No neighbour position is used.
    """
    pose: projective.Pose
    order: np.ndarray
    conditional: np.ndarray

    @classmethod
    def read(cls, model, cam, q, valid):
        pose = projective.Pose.read(model['corners'],cam)
        corners = pose.points()
        order = np.array([1,2,0] if pose.side[1]>=pose.side[2] else [2,1,0])
        tiles = bundle.quantized_observations(cam,corners,q,valid)
        axes = tiles.ray[:,3].astype(int)
        w = tiles.inverse_sigma
        resid,_ = projective.native(pose,tiles,*pose.differential())
        native = face_information.depth_jacobian(pose,tiles,order)
        depth = transfer.whitening(native,w,axes,transfer.offsets(resid,w,axes))
        visible = np.unique([ab[:2] for ab in lines.visible(corners,cam)])
        optic = leverage.physical_jacobian(pose,order)[:,visible].reshape(-1,9)
        j = np.vstack((optic,depth))
        response,_,rank,_ = np.linalg.lstsq(j[:,:6],-j[:,6:],rcond=None)
        need(rank==6 and np.isfinite(response).all(),'unobservable_motion')
        return cls(pose,order,response)

    def move(self,dims):
        prior = self.pose
        dims = np.asarray(dims,float)
        need(dims.shape==(3,) and np.isfinite(dims).all() and dims.min()>0.
             and dims[0]>=dims[1], 'invalid_sides')
        z = np.log(dims/prior.side[self.order])
        need(np.max(abs(z))<LIMIT, 'shape_jump')
        delta = self.conditional @ z
        scale = prior.displacement()
        # The disparity column is a pure radial translation at fixed
        # physical lengths. Do not rescale the new dimensions here.
        shift = delta[2]*scale/prior.cam['baseline_mm']
        need(np.isfinite(delta).all() and abs(shift) < .2, 'pose_jump')
        center = (prior.center + np.r_[scale*delta[:2],0.])/(1.+shift)
        axes = prior.axes @ cv2.Rodrigues(delta[3:])[0].T
        return Pose(center,axes,dims[np.argsort(self.order)])


def compatibility(old,pose,cam):
    original = np.asarray(old['corners'],float)
    x = pose.xyz
    need(np.isfinite(x).all() and x[:,2].min()>60.
         and np.array_equal(lines.facing(x,cam),lines.facing(original,cam)),
         'changed_visibility')
    shift = np.linalg.norm(lines.projection(x,cam)-lines.projection(original,cam),axis=2)
    need(shift.max()<=gram.MAX_MOVE_PX, 'image_step')
    dq = cam['fx']*cam['baseline_mm']*(1./x[:,2]-1./original[:,2])
    need(abs(dq).max()<=.75, 'native_step')
    pose.model(cam)
    return float(shift.max())


def variants(snapshots,model,cam,q,valid):
    need(len(snapshots) in (2,3) and
         np.allclose(snapshots[-1].panel.spans,model['dims'],atol=1.e-6,rtol=0.),
         'unexpected_anchor')
    dims, product = aggregate(snapshots)
    change = Sensitivity.read(model,cam,q,valid)
    proposed = dict.fromkeys(ARMS)
    stats = {}
    for arm in ARMS:
        target = product if arm in ('product','coupled') else dims
        try:
            need(target is not None,'volume_unresolved')
            if arm in ('motion','coupled'):
                new = change.move(target)
            else:
                box,_ = gram.support(model,target,cam)
                new = Pose.from_vertices(box['corners'])
            stats[arm] = compatibility(model,new,cam)
            proposed[arm] = new
        except measure.NUMERIC as exc:
            stats[arm] = str(exc)[:48]
    return proposed, stats


def linked(key,graph,views,model,cam,q,valid):
    # Offline control: use exactly the same two witnesses in every arm.
    linked,choices = three_stop.candidates(key,graph,views)
    i,j = choices['bottleneck']
    variants_here,stats = variants([views[i],views[j],views[key]],model,cam,q,valid)
    stats.update(linked=len(linked))
    return variants_here,stats
