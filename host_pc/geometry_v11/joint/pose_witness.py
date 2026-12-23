"""Experimental position-only challenge for a previously observed rigid box.

The anchor is supplied by the independent stereo solver. Reproject its
original surface witnesses to CURRENT measured ranges. A rigid pose never
counts as a new set of dimensions. There is no image synthesis or model
carry-over after a failed check.
"""
from copy import copy
import numpy as np
from .. import panels, edge_motion
from ..panels import need
from . import lines


class Evidence:
    """Transport the original face samples by metric rotation and translation."""

    def __init__(self, engine, anchor):
        self.anchor = anchor
        self.cam = engine.cam
        self.base = anchor.frame.project(np.zeros(6))
        self.start = np.asarray(engine.start)
        self.surface = engine.patch
        self.facing = lines.facing(self.start, self.cam)
        p = self.surface
        need(np.all(p.seed>p.cx_delta), "anchor_behind")
        self.xyz = p.rays*(p.fb/(p.seed-p.cx_delta))[:, None]
        need(np.allclose(self.base["center"], self.start.mean(0), atol=1.e-4),
             "seed_coordinate_mismatch")

    def check(self, fit, q, conf):
        # A rigid pose preserves the original axes, including any relabeling
        # of the vertical axis used by the edge search.
        p = np.asarray(fit["p"], float)
        need(p.shape==(6,) and np.all(p[3:]==0.) and fit["inherited_dimensions"] is True,
             "not_rigid")
        x = self.anchor.frame.project(p)
        R = self.base["B"].T@x["B"]
        offset = x["center"]-self.base["center"]@R
        moved = self.start@R+offset
        now = lines.facing(moved, self.cam)
        ids = self.surface.supported
        need(np.array_equal(now[:, ids], self.facing[:, ids]), "newly_hidden_surface")
        xyz = self.xyz@R+offset
        need(np.all(xyz[:, 2] > 0.), "behind")
        xy = np.rint(panels.project(xyz, self.cam)).astype(int)
        need(np.all(xy>=0) and np.all(xy<q.shape[::-1]), "clipped_probe")
        # Use ONLY at-pixel raw Q6. Round the projection and recompute the
        # expectation on the resulting camera ray, avoiding subpixel mixing.
        w = copy(self.surface)
        w.x, w.y = xy.T
        w.rays = panels.rays(xy, self.cam)
        w.seed = w.predict(moved)
        w.reference = w.seed+(self.surface.reference-self.surface.seed)
        d, weight, _ = w.measure(q, conf)
        take = weight>0.
        keys = w.x+w.y*q.shape[1]
        counts = []
        for f in w.by_face:
            good = f[take[f]]
            n = int(np.unique(keys[good]).size)
            counts.append(n if n>=8 and 2*n>=len(good) else 0)
        need(np.count_nonzero(counts)>=2, "compressed_surface")
        residual = float(np.median(abs(d[take])))
        need(residual<.30, "off_surface")
        # An identity guard cannot be replaced with smooth pose history.
        return dict(samples=counts,median_px=residual)


class Position:
    """One explicit seed. Stop at the first mismatch. No dimensions escape."""

    def __init__(self, engine, model, data):
        self.failed = False
        self.pose = None
        self.anchor = edge_motion.Anchor(model, engine.cam, data)
        self.evidence = Evidence(engine, self.anchor)

    def advance(self, data):
        need(not self.failed, "track_closed")
        self.failed = True
        fit = self.anchor.locate(data, initial=self.pose, mode="pose")
        checks = self.evidence.check(fit, data[2], data[3])
        xyz = np.asarray(fit["box"]["xyz"])
        need(np.isfinite(xyz).all(), "invalid_center")
        self.pose = fit["p"]
        self.failed = False
        return dict(xyz=xyz.tolist(), checks=checks, position_only=True,
                    inherited_dimensions=True, accuracy_verified=False)
