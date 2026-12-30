"""Scale about the binocular midpoint while separating contact from radiometry."""
from dataclasses import dataclass

import numpy as np

from ... import measure
from ...joint import lines
from ...panels import need


@dataclass(frozen=True, repr=False)
class Contact:
    cam: dict
    n: np.ndarray
    h: float
    points: np.ndarray
    size: np.ndarray
    middle: np.ndarray
    midpoint_height: float
    bottom_depth: float
    sigma: float

    @classmethod
    def build(cls, cam, normal, height, base):
        points = np.array(base["corners"], float)
        shape = measure.geometry(base["dims"], points, cam, base["xyz"])
        need(base["accuracy_verified"] is False and
             all(np.allclose(shape[k], base[k], atol=1.e-7, rtol=0.) for k in ("left", "right")),
             "invalid_prior")
        n = np.array(normal, float)
        h = float(height)
        need(n.shape == (3,) and np.isfinite(h) and h > 0.
             and abs(np.linalg.norm(n)-1.) < 1.e-6, "missing_floor")
        need(lines.basis(points)[0][0]@n > np.cos(np.radians(3.)), "tilted_upright")
        middle = np.array([.5*cam["baseline_mm"], 0., 0.])
        hm = h+n@middle
        foot = -(points[::2]-middle)@n
        depth = float(foot.mean())
        sigma = float(np.hypot(2., .004*points[:, 2].mean()))
        need(hm > 0. and foot.min() > 0., "inverted_floor")
        need(abs(foot-depth).max() <= 2.*sigma, "bottom_not_parallel")
        return cls(cam, n, h, points, np.array(shape["dims"]), middle, float(hm), depth, sigma)

    def describe(self):
        return dict(normal=self.n.tolist(), height_mm=self.h, midpoint_height_mm=self.midpoint_height,
                    bottom_mm=self.bottom_depth, gap_mm=self.midpoint_height-self.bottom_depth)

    def factor(self, floor_scale):
        # At the new contact, (s * (F-M)) . n = -floor_scale * (h+n.M).
        need(np.isfinite(floor_scale) and floor_scale > 0., "invalid_floor_scale")
        return float(floor_scale*self.midpoint_height/self.bottom_depth)

    def proposal(self, floor_scale):
        scale = self.factor(floor_scale)
        need(abs(np.log(scale)) <= np.log(1.08), "outside_shape")
        xyz = self.middle+(self.points-self.middle)*scale
        need(np.array_equal(lines.facing(self.points, self.cam), lines.facing(xyz, self.cam)),
             "changed_face")
        qshift = self.cam["fx"]*self.cam["baseline_mm"]*(1./xyz[:, 2]-1./self.points[:, 2])
        need(abs(qshift).max() <= .75, "box_outside_native_tube")
        d = lines.projection(xyz, self.cam)-lines.projection(self.points, self.cam)
        need(np.linalg.norm(d, axis=2).max() <= 4. and abs(d.mean(0)).max() <= 1.e-6,
             "changed_midpoint_projection")
        bottoms = -(xyz[::2]-self.middle)@self.n
        gap = self.midpoint_height-bottoms.mean()
        need(abs(bottoms.mean()-floor_scale*self.midpoint_height) <= 1.e-6
             and abs(bottoms-bottoms.mean()).max() <= 2.*self.sigma, "contact_conflict")
        # Preserve the observed ground as an independent veto for both arms.
        need(abs(gap) <= max(abs(self.midpoint_height-self.bottom_depth), 2.*self.sigma),
             "original_floor_conflict")
        return measure.geometry(scale*self.size, xyz, self.cam)
