"""Development-only contour refinement, no approval or measured output."""
import numpy as np
from ...panels import need
from ...joint import lines
from ..support_fit.kinematic import Pose
from .joint import Lean, Faces, solve
from . import pencils


def estimate(pose, cam, n, h, sigma, eyes, q, valid, radius=9., passes=2):
    need(q.ndim == 2 and q.dtype == np.uint16 and valid.shape == q.shape and
         valid.dtype == bool and len(eyes) == 2 and
         all(img.shape == q.shape and img.dtype == np.uint8 for img in eyes), 'bad_evidence')
    rig = Lean.make(cam, pose, n, h, sigma)
    x = rig.vector(pose)
    original = rig.projection(x)
    first = pose
    for i in range(passes):
        obs, stats = pencils.observe(eyes, pose.xyz, cam, radius if i == 0 else 3.)
        faces = Faces.read(rig, x, q, valid)
        x,out = solve(rig, x, obs, faces)
        stats.update(out)
        pose = rig.model(x)
        need(pose.xyz[:, 2].min() > 0., 'behind_camera')
        if i == 0:
            first = pose
    stats['total'] = float(np.linalg.norm(rig.projection(x)-original,axis=2).max())
    return first, pose, stats


def inspect(pose, cam, stats):
    need(stats['boundary'] >= 4 and stats['plane_count'] >= 2 and stats['edge75'] < 1.3
         and stats['depth75'] <= .38 and abs(stats['seat']) <= 5. and stats['total'] <= 18.,
         'inconsistent_contour')
    uv = lines.projection(pose.xyz, cam)
    need((uv > 3.).all() and (uv < [cam.get('width',640)-4,cam.get('height',480)-4]).all(),
         'cut_boundary')
    return pose
