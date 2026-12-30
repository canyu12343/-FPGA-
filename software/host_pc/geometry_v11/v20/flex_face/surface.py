"""Ray intersection with one smooth deflection mode pinned to all four edges.

Lengths and signed amplitudes are in mm. Positive amplitude moves the face
centre towards its outward normal. The output hull always stays a cuboid.
"""
from dataclasses import dataclass

import numpy as np

from ...optics import projective as pg
from ...panels import need


def shape(u, v):
    """Unit centre displacement, its du, and its dv."""
    x, y = 4.*u*(1.-u), 4.*v*(1.-v)
    return x*y, 4.*(1.-2.*u)*y, 4.*(1.-2.*v)*x


@dataclass(frozen=True)
class Hit:
    depth: np.ndarray
    u: np.ndarray
    v: np.ndarray
    phi: np.ndarray
    disparity: np.ndarray
    pose_jac: np.ndarray
    amplitude_jac: np.ndarray


def intersection(pose, rays, axis, corner, amplitude=0., differential=None):
    """Solve F = n.(z*r - anchor) - amplitude*shape(u(z),v(z)) = 0.

    The bracket ends at unit deflection or the first face boundary. A
    bound on |d shape/dz| ensures the visible intersection is unique.
    All derivatives are implicit, at fixed measured pixel coordinates.
    """
    rays = np.asarray(rays, float)
    need(axis in (0, 1, 2) and corner in (0, 1 << axis), "wrong_face_anchor")
    need(rays.ndim == 2 and rays.shape[1] == 3 and len(rays) and np.isfinite(rays).all()
         and np.allclose(rays[:, 2], 1.) and np.isfinite(amplitude), "bad_face_rays")
    j, k = (axis+1) % 3, (axis+2) % 3
    sign = 1. if corner else -1.
    points, jac, turn = pose.differential() if differential is None else differential
    anchor, da = points[corner], jac[corner]
    n = sign*pose.axes[axis]
    lengths = pose.side[[j, k]]
    tangents = pose.axes[[j, k]]/lengths[:, None]
    direction = rays @ n
    slope = rays @ tangents.T
    need(2.*abs(amplitude) < pose.side[axis] and 4.*abs(amplitude) < min(lengths),
         "excessive_deflection")
    # |d phi/du|, |d phi/dv| <= 4 in the physical domain.
    def visible(d, s):
        return np.all(d + 4.*abs(amplitude)*np.abs(s).sum(axis=1) < -1.e-7)
    need(visible(direction, slope), "fold_or_grazing")
    z0 = (n @ anchor)/direction
    origin = (z0[:, None]*rays - anchor) @ tangents.T
    need(np.all(z0 > 0.) and np.all((origin >= -1.e-8) & (origin <= 1.+1.e-8)),
         "outside_face")
    origin = origin.clip(0., 1.)

    def equation(z):
        u, v = (origin + (z-z0)[:, None]*slope).T
        phi, du, dv = shape(u, v)
        deriv = direction - amplitude*(du*slope[:, 0]+dv*slope[:, 1])
        return (z-z0)*direction-amplitude*phi, deriv, u, v, phi, du, dv

    z = z0.copy()
    if amplitude != 0.:
        dz = amplitude/direction
        step = slope*dz[:, None]
        edge = np.where(step > 0., 1.-origin, -origin)
        frac = np.divide(edge, step, out=np.ones_like(step), where=step != 0.)
        end = z0 + dz*np.minimum(1., frac.min(axis=1))
        low, high = np.minimum(z0, end), np.maximum(z0, end)
        need(np.all(low > 0.), "invalid_depth_bracket")
        for _ in range(32):
            f, deriv, *_ = equation(z)
            done = abs(f) <= 1.e-9
            if done.all():
                break
            low = np.where(f > 0., z, low)
            high = np.where(f < 0., z, high)
            trial = z - f/deriv
            trial = np.where((trial >= low) & (trial <= high), trial, (low+high)*.5)
            z = np.where(done, z, trial)
    f, deriv, u, v, phi, du, dv = equation(z)
    need(np.max(abs(f)) < 1.e-7 and np.min([u, v]) >= -1.e-7
         and np.max([u, v]) <= 1.+1.e-7, "unresolved_surface")
    right = rays.copy()
    right[:, 0] -= pose.cam["baseline_mm"]/z
    need(visible(right @ n, right @ tangents.T), "right_fold_or_grazing")
    offset = z[:, None]*rays - anchor

    def component(i):
        # d[(z*r-anchor).axis_i] at constant z, in Pose.step coordinates.
        out = np.broadcast_to(-pose.axes[i] @ da, (len(z), 9)).copy()
        out[:, 3:6] += offset @ turn[i]
        return out

    df = sign*component(axis)
    for i, coord, coeff in ((j, u, du), (k, v, dv)):
        dside = pose.axes[i] @ (jac[1 << i] - jac[0])
        dlocal = (component(i) - coord[:, None]*dside)/pose.side[i]
        df -= (amplitude*coeff)[:, None]*dlocal
    predicted = pose.cam["fx"]*pose.cam["baseline_mm"]/z
    factor = predicted/(z*deriv)
    return Hit(z, u, v, phi, predicted, factor[:, None]*df, -factor*phi)


def native(pose, obs, amplitudes, active, differential=None):
    """Use exactly pg.native on all inactive faces. Add one column per active face."""
    args = pose.differential() if differential is None else differential
    residual, jac = pg.native(pose, obs, *args)
    axis = obs.ray[:, 3].astype(int)
    extra = np.zeros((len(residual), len(active)))
    need(len(set(active)) == len(active), "repeated_face")
    for col, (face, amp) in enumerate(zip(active, amplitudes, strict=True)):
        ids = axis == face
        hit = intersection(pose, obs.ray[ids, :3], face, obs.index[face], amp, args)
        residual[ids] = hit.disparity - obs.code[ids]
        jac[ids] = hit.pose_jac
        extra[ids, col] = hit.amplitude_jac
    return residual, jac, extra
