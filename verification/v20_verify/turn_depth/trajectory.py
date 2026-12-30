"""Analytic forward stereo on two finite walls. No images or archived data."""
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Rig:
    width: int
    height: int
    focal: float
    baseline: float = 30.


RIGS = (Rig(640, 480, 600.), Rig(1280, 720, 1120.))
STOPS = np.repeat([True, False, True, False, True], [8, 12, 8, 12, 8])
MATCHED = np.arange(len(STOPS)) % 2 == 0


@dataclass(frozen=True)
class Geometry:
    sides: np.ndarray      # millimetres, used only in simulation and scoring
    midpoint: np.ndarray   # centre relative to binocular midpoint
    angles: np.ndarray     # radians


def scene(index):
    """Two independent geometries at each of three nominal distances."""
    g = np.random.default_rng(62470+index)
    shape = g.uniform([340., 170., 230.], [420., 215., 290.])
    z = 1000.*(1+index//2)
    center = np.array([g.uniform(-.012, .012)*z, g.uniform(.005, .02)*z, z])
    a, b, c = np.radians([32., 52., 72.]+g.uniform(-.8, .8, 3))
    u = np.arange(1., 13.)/13.
    progress = u*u*(3.-2.*u)
    theta = np.r_[np.full(8, a), a+(b-a)*progress, np.full(8, b),
                  b+(c-b)*progress, np.full(8, c)]
    return Geometry(shape, center, theta)


def _wall(geom, rig, plane):
    """Choose four nearby addresses per printed track and intersect true rays.

    Left pixel addresses lie on a 2x2 stencil. A footprint is NOT a set
    of independent depths. A fixed camera views the same two walls throughout.
    """
    f, B = rig.focal, rig.baseline
    cx, cy = (rig.width-1)*.5, (rig.height-1)*.5
    x, y, z = geom.midpoint+[B*.5, 0., 0.]
    side, other, h = geom.sides[plane], geom.sides[1-plane], geom.sides[2]
    t = geom.angles[:, None]
    a, b = (np.cos(t), np.sin(t)), (-np.sin(t), np.cos(t))
    (nx, nz), (tx, tz) = (a, b) if plane == 0 else (b, a)
    ox, oz = x-.5*side*nx, z-.5*side*nz
    r = other*np.tile([-.20, 0., .20], 3)
    k = h*np.repeat([-.23, 0., .23], 3)
    u = np.floor(cx+f*(ox+tx*r)/(oz+tz*r)).astype(int)
    v = np.floor(cy+f*(y+k)/(oz+tz*r)).astype(int)
    u = np.repeat(u, 4, axis=1)+np.tile([0, 1, 0, 1], 9)
    v = np.repeat(v, 4, axis=1)+np.tile([0, 0, 1, 1], 9)
    # Solve along the physical wall tangent; then reproject into the right
    # camera. This is independent of the normalized trajectory formula below.
    lam = ((u-cx)*oz-f*ox)/(f*tx-(u-cx)*tz)
    depth = oz+lam*tz
    right = cx+f*(ox+lam*tx-B)/depth
    if not ((abs(lam) < .5*other) & (abs((v-cy)*depth/f-y) < .5*h)
            & (depth > 0.) & (right >= 0.) & (u < rig.width)
            & (v >= 0) & (v < rig.height) & (u-right > 1.) & (u-right < 94.)).all():
        raise ValueError("invalid_simulated_visibility")
    return u, v, u-right


def _trajectory(geom, rig, plane, u, drift):
    """Dimensionless depth supplied by an idealized planar homography.

    The diagnostic perturbation changes only the assumed angular path.
    The projected pixel, its stereo observation and its noise stay fixed.
    """
    theta = geom.angles
    progress = (theta-theta[0])/(theta[-1]-theta[0])
    t = (theta+np.radians(drift)*progress)[:, None]
    nx, nz = (np.cos(t), np.sin(t)) if plane == 0 else (-np.sin(t), np.cos(t))
    x, _, z = (geom.midpoint+[rig.baseline*.5, 0., 0.])/geom.sides[2]
    ratio = geom.sides[plane]/geom.sides[2]
    ray_x = (u-(rig.width-1)*.5)/rig.focal
    return (ray_x*nx+nz)/(x*nx+z*nz-.5*ratio)


def forward(geom, rig):
    first, second = (_wall(geom, rig, i) for i in (0, 1))
    u, v, d = (np.hstack(pair) for pair in zip(first, second, strict=True))
    if np.any(np.diff(np.sort(v*rig.width+u, axis=1), axis=1) == 0):
        raise ValueError("duplicate_pixel")
    rays = {}
    for error in (0., .5):
        rays[error] = np.hstack([_trajectory(geom, rig, i, w[0], error)
                                 for i, w in enumerate((first, second))])
    return u, v, d, rays


def draw_noise(rig, u, v, seed):
    """Lazy draws at the observed cells of a full-frame random field."""
    rng = np.random.default_rng(seed)
    global_term = rng.normal(0., .08, (len(u), 1))
    rows = np.arange(len(u))[:, None]*(rig.height//4)
    key = (rows+v//4)*(rig.width//4)+u//4
    cells, back = np.unique(key.ravel(), return_inverse=True)
    local = rng.normal(0., .20, len(cells))
    tag = rng.integers(0, 100, len(cells))
    errors = rng.integers(64, 94*64, len(cells))
    back = back.reshape(key.shape)
    return global_term+local[back], tag[back], errors[back]


def encode(disparity, noise, bias):
    error, tag, bad = noise
    observed = np.rint((disparity+error+bias)*64.).astype(np.int32)
    if not ((observed > 0) & (observed < 96*64)).all():
        raise ValueError("outside_q6")
    return np.where(tag < 22, 0, np.where(tag >= 98, bad, observed)).astype(np.uint16)
