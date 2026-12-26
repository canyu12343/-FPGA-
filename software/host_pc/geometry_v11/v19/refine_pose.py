"""Cross-check a conflicting upright with calibrated binocular vanishing lines."""
import cv2
import numpy as np

from ..joint import lines
from ..optics import projective as pg
from ..panels import need
from ..quality import slabs


def bearings(rims, seed):
    """Collapse each edge to one robust plane through each camera centre."""
    cam = seed.cam
    vertices = seed.points()
    uv = lines.projection(vertices, cam)
    principal = np.array([[cam["cx"], cam["cy"]], [cam["cx"]-cam["d_cx"], cam["cy"]]])
    indices, normals = [], []
    for i, j in np.unique(rims.edges, axis=0):
        selected = (rims.edges[:, 0] == i) & (rims.edges[:, 1] == j)
        if selected.sum() < 8:
            continue
        k = int(i ^ j).bit_length()-1
        edge = uv[:, j]-uv[:, i]
        length = np.linalg.norm(edge, axis=1)
        if length.min() < 12.:
            continue
        along = edge/length[:, None]
        normal = along[:, [1, 0]]*[-1., 1.]
        center = uv[:, i]+edge*.5
        delta = rims.target[:, selected]-center[:, None]
        x = np.sum(delta*along[:, None], -1)/length[:, None]
        y = np.sum(delta*normal[:, None], -1)
        if np.ptp(x, axis=1).min() < .5:
            continue
        weights = rims.spread[selected]**-2
        design = np.stack([np.ones_like(x), x], axis=-1)
        offset = np.column_stack([np.median(y, axis=1), np.zeros(2)])
        for _ in range(5):
            err = y-(design@offset[..., None])[..., 0]
            w = weights/np.hypot(1., err/.38)
            a = design.swapaxes(1, 2)*w[:, None]
            gram = a@design
            offset = np.linalg.solve(gram, a@y[..., None])[..., 0]
        if np.max(1.4826*np.median(abs(err), axis=1)) > 1.25:
            continue
        # Reconstruct the homogeneous line and apply K transpose.
        line = normal-offset[:, 1, None]*along/length[:, None]
        last = np.sum(line*(principal-center), axis=1)-offset[:, 0]
        plane = np.column_stack([line*[cam["fx"], cam["fy"]], last])
        delta = seed.side[k]/vertices[[i, j], 2].mean()
        energy = np.maximum(1., np.sum(err*err*w, axis=1))
        std = np.sqrt(np.linalg.inv(gram)[:, 1, 1]*energy+.35**2)
        if abs(np.diff(seed.axes[k]@plane.T)[0])*delta > np.hypot(*std)*2.:
            continue
        indices.extend((k, k))
        normals.extend(plane*delta/std[:, None])
    need(set(indices) == {0, 1, 2}, "unobserved_vanishing_direction")
    return np.asarray(indices), np.asarray(normals)


def direction(system, rims):
    """Fix measured gravity, then find one yaw satisfying the three line families."""
    up = system.chart.n
    seed = system.seed
    axes = slabs.level(seed.axes, up)
    k, plane = bearings(rims, seed)
    angle = 0.
    for _ in range(5):
        err = np.sum(plane*axes[k], -1)
        jac = np.cross(axes[k], plane)@up
        g = jac/np.hypot(1., err/1.5)
        step = -(g@err+angle/.08**2)/(g@jac+1./.08**2)
        angle += step
        axes = axes@cv2.Rodrigues(up*step)[0].T
        if abs(step) < 1.e-6:
            break
    need(abs(angle) < .12, "ambiguous_spin")
    return cv2.Rodrigues((seed.axes.T@axes).T)[0].ravel()


def extent(system, axes, optics):
    """Re-estimate signed spans at one independently measured orientation."""
    seed, data = system.seed, system.data
    pose = pg.Pose(seed.center, axes, seed.side, seed.cam)
    free = np.eye(9)[:, [0, 1, 2, 6, 7, 8]]
    prior = np.array([3., 3., .20, 6., 6., 6.])**-2
    # No resolved lid. Keep apparent vertical span within the two half-pixel
    # intensity uncertainties already used for the ordinary relevel check.
    prior[3] += 2./.5**2
    axis = data.ray[:, 3].astype(int)
    mass = np.bincount(axis, weights=data.inverse_sigma**2, minlength=3)
    strength = data.inverse_sigma**2/(1.+mass[axis]*.025**2)
    total = np.zeros(6)
    for _ in range(5):
        p, g, dn = pose.differential()
        uv, du = pg.optical(seed.cam, p, g)
        _, h, rhs = optics.normal(uv, du, free)
        q, j = pg.native(pose, data, p, g, dn)
        m = j@free
        wt = strength/np.hypot(1., q/.18)
        h += (m.T*wt)@m+np.diag(prior)
        rhs += m.T@(wt*q)+total*prior
        r, gap = pg.ground(system.chart, pose, p, g, dn)
        a = gap[3]@free
        h += np.outer(a, a)
        rhs += a*r[3]
        step = np.linalg.solve(h, -rhs)
        total += step
        pose = pose.step(free@step)
        if np.linalg.norm(step) < .001:
            break
    return pose
