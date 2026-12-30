"""Conditioned on the old hull. Background membership needs actual farther Q6."""
from dataclasses import dataclass

import numpy as np

from ...panels import need
from .region import ZERO, BLUR, PROBE


NEAR = np.arange(-8, -4)
FAR = np.arange(9, 25)


def bounds(x, y):
    need(x.min() >= 0 and x.max() < 640 and y.min() >= 0 and y.max() < 480, "outside_vga")


def sample(ev, x, y):
    bounds(x, y)
    codes = ev.med[1:3, y[..., None], x]
    valid = ev.pairs[1:3, y[..., None], x] & (codes > 0) & (codes < 6144)
    return codes.astype(float)/64., valid


@dataclass(frozen=True, repr=False)
class Depth:
    x: np.ndarray
    y: np.ndarray
    q: np.ndarray
    valid: np.ndarray
    eligible: np.ndarray
    supported: np.ndarray

    @classmethod
    def observe(cls, region, ev):
        need(ev.med.shape == ev.pairs.shape == (3, 480, 640)
             and ev.med.dtype == np.uint16 and ev.pairs.dtype == bool, "native_halves_required")
        x0 = region.sites(0, NEAR)
        y = region.y
        near, ok = sample(ev, x0, y)
        uv = np.stack([x0, np.broadcast_to(y[..., None], x0.shape)], axis=-1)
        front = region.wall.plane(uv, region.cam)
        confirms = (ok & (abs(near-front) <= .75)).sum(axis=(2, 3)) >= 2
        x = region.sites(0, FAR)
        q, valid = sample(ev, x, y)
        edge = region.edges[0, ..., ZERO] - region.edges[1, ..., ZERO]
        # A returned closer slab is a veto. A missing sample cannot count
        # as a positive witness for either foreground or background.
        nearer = (valid & (q > edge[..., None]+.75)).sum(axis=(2, 3))
        far = (valid & (q < edge[..., None]-.75)).sum(axis=(2, 3))
        supported = confirms & (far >= 6) & (nearer <= 1)
        ids = np.flatnonzero(supported[0])
        need(len(ids) >= 4 and ids[-1]-ids[0] >= len(y)//2, "missing_depth_jump")
        return cls(x, np.broadcast_to(y[..., None], x.shape), q, valid, ids, supported)

    def fit(self, ids):
        # No filtering on the old wall's residual or candidate width.
        valid = self.valid[0, ids]
        x, y = self.x[ids][valid], self.y[ids][valid]
        value = self.q[0, ids][valid]
        xy = np.c_[x, y]
        scale = xy.std(0)
        need(len(x) >= 12 and scale.min() > 1., "unobserved_background")
        design = np.c_[(xy-xy.mean(0))/scale, np.ones(len(x))]
        weight = np.broadcast_to(1./valid.sum(axis=(1, 2))[:, None, None], valid.shape)[valid]
        robust = np.ones(len(value))
        for _ in range(6):
            jac = design.T*(weight*robust)
            normal = jac@design
            need(np.linalg.cond(normal) < 400., "weak_background_plane")
            beta = np.linalg.solve(normal, jac@value)
            error = design@beta-value
            robust = 1./np.hypot(1., error/.18)
        need(np.median(abs(error)) <= .30, "no_single_background")
        a, b = beta[:2]/scale
        plane = Plane(float(a), float(b), float(beta[-1]-xy.mean(0)@[a, b]))
        need(abs(plane.a) < .5, "unstable_inverse_warp")
        return plane

    def verify(self, plane, ids, half):
        valid = self.valid[half, ids]
        need(self.supported[half, ids].all(), "unconfirmed_depth_jump")
        err = abs(plane.disparity(self.x[ids], self.y[ids])-self.q[half, ids])
        medians = [float(np.median(e[v])) for e, v in zip(err, valid, strict=True)]
        need(max(medians) <= .50 and np.median(err[valid]) <= .30, "background_changed")
        return max(medians)


@dataclass(frozen=True)
class Plane:
    a: float
    b: float
    c: float

    def disparity(self, x, y):
        # RAW Q6/64, including d_cx. Both x and y are left-image coordinates.
        return self.a*x+self.b*y+self.c

    def source(self, target, x, y):
        # Invert the affine warp exactly when the right image is the target.
        if target == 0:
            return x-self.disparity(x, y)
        return (x+self.b*y+self.c)/(1.-self.a)

    def check_strip(self, region, ids):
        x = region.sites(region.target, PROBE)[ids]
        y = region.y[ids, :, None]
        source = self.source(region.target, x, y)
        bounds(np.floor(source), y)
        bounds(np.ceil(source), y)
        d = region.sign*(x-source)
        need(d.min() > max(0., region.cam["d_cx"]) and d.max() < 96., "invalid_background")
        # Both actual interpolation taps must see beyond the outermost
        # possible new edge, with a two-sigma PSF buffer. No per-fit censoring.
        other = 1-region.target
        nearest = np.floor(source) if region.sign > 0 else np.ceil(source)
        edge = region.edges[other, ids, :, -1, None]
        free = region.sign*(nearest-edge)/np.hypot(1., region.slopes[other, -1])
        need(free.min() >= 2.*np.hypot(max(BLUR), 1./np.sqrt(12.)), "narrow_reveal")
        return float(free.min())
