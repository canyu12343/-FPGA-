"""Directional three-view transfer using line normals seen in both eyes.

The measured curves contribute precision only. An erroneous step, shadow
or printed stroke cannot directly displace a vertex. Three closures are a
research admission condition, never proof of parcel identity.
"""
from dataclasses import dataclass

import numpy as np

from ... import measure
from ...joint import bundle, lines
from ...optics import projective
from ...panels import need
from ...v20 import face_information
from ...v20.registration import leverage
from ...v20.triad import triangles
from .. import three_stop,transfer
from ..contour import pencils

ARMS = ('panel','slope','strokes','tilt','prioritized')


def normal_rows(uv,jac,trace):
    """Normal derivative of a detected line at arbitrary tangential position.

    Total squared weight of one eye/edge is capped by the optical front end.
    Every sample along the edge constrains only the normal component. No
    endpoint, missing corner or tangent observation is added.
    """
    eyes = trace.eye
    left,right = trace.pair.T
    p,q = uv[eyes,left],uv[eyes,right]
    d = q-p
    length = np.linalg.norm(d,axis=1)
    need(np.isfinite(length).all() and np.all(length>1.e-6),'degenerate_line')
    t = np.sum((trace.target-p)*d,axis=1)/(length*length)
    normal = (d[:,::-1]*[-1.,1.])/length[:,None]
    first,second = jac[eyes,left],jac[eyes,right]
    deriv = first+(second-first)*t[:,None,None]
    return -np.einsum('ij,ijk->ik',normal,deriv)


def line_votes(uv,jac,trace):
    """One vote at most per side and eye. A pair shares its weaker support."""
    count = len(trace.eye)//2
    a,b = slice(0,count),slice(count,None)
    need(count and len(trace.eye)==2*count and (trace.eye[a]==0).all() and
         (trace.eye[b]==1).all() and np.array_equal(trace.pair[a],trace.pair[b]) and
         np.array_equal(trace.outer[a],trace.outer[b]),'unpaired_edges')
    raw = normal_rows(uv,jac,trace)
    delta = trace.distance(uv)
    worst = np.maximum(np.abs(delta[a]),np.abs(delta[b]))
    # Cauchy downweight above one pixel, never move a central estimate.
    reliability = np.minimum(trace.weight[a],trace.weight[b])/np.hypot(1.,worst)
    key = trace.pair[a]@np.array([8,1])
    norm = np.sqrt(np.bincount(key,weights=reliability**2)[key])
    reliability = reliability/np.maximum(norm,1.)
    need(np.isfinite(reliability).all() and np.min(reliability)>0.,'invalid_weight')
    return raw*np.tile(reliability,2)[:,None]


@dataclass(frozen=True)
class Shot:
    panel: object
    slope: object
    strokes: object
    tilt: object
    support: int
    reason: str

    @classmethod
    def read(cls,shape,cam,ev):
        ref = three_stop.Snapshot.measure(shape,cam,*ev.observed).checked()
        try:
            pose = projective.Pose.read(shape['corners'],cam)
            xyz = pose.points()
            order = [1,2,0] if pose.side[1]>=pose.side[2] else [2,1,0]
            trace,stats = pencils.observe(ev.eyes,xyz,cam,3.)
            jac = leverage.physical_jacobian(pose,order)
            optical = line_votes(lines.projection(xyz,cam),jac,trace)
            tiles = bundle.quantized_observations(cam,xyz,*ev.observed)
            depth = face_information.depth_jacobian(pose,tiles,order)
            r,_ = projective.native(pose,tiles,*pose.differential())
            face = tiles.ray[:,3].astype(int)
            w = tiles.inverse_sigma
            weights = transfer.offsets(r,w,face)
            panel = transfer.whitening(depth,w,face,weights)
            slope = face_information.profile(depth,face,w,'slope')
            def obs(votes):
                p = leverage.precision(np.vstack((optical,votes)))
                need(np.isfinite(p).all() and np.linalg.eigvalsh(p).min()>0.,
                     'invalid_measured_precision')
                return leverage.Observation(ref.panel.spans,p)
            return cls(ref.panel,ref.slope,obs(panel),obs(slope),stats['retained'],'observed')
        except measure.NUMERIC as exc:
            return cls(ref.panel,ref.slope,None,None,0,str(exc)[:60] or 'unobserved')


def compare(key,graph,views,base,cam):
    cycles = triangles(key,graph)
    need(cycles,'no_direct_cycle')
    others = sorted(set().union(*cycles))
    need(key in views and all(k in views for k in others),'missing_link')
    keys = [key,*others]
    outputs = dict.fromkeys(ARMS)
    diag = dict(linked=len(keys),lines=views[key].support)
    for arm in ARMS:
        try:
            if arm=='prioritized':
                # Limit actual shape transfer to two peers from a single
                # direct triangle. Do not fall back to a disjoint pair.
                pairs = [[views[i].strokes for i in (key,j,k)] for j,k in cycles]
                eligible = [p for p in pairs if all(s is not None for s in p)]
                need(eligible,'no_measured_triangle')
                items = min(eligible,key=lambda t:three_stop.loss(t)['bottleneck'])
            else:
                items = [getattr(views[i],arm) for i in keys]
                need(all(v is not None for v in items),'missing_line_support')
            outputs[arm],diag[arm] = three_stop.place(items,base,cam)
        except measure.NUMERIC as exc:
            diag[arm] = str(exc)[:48] or 'unavailable'
    return outputs,diag
