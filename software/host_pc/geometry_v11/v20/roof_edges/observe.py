"""Independent still acquisition from two front creases and both roof rims."""

from copy import copy

import numpy as np

from ...optics import projective
from ...panels import need
from .. import extent, still_fast, wire
from ..perimeter.scene import mean
from . import line, plane, project


def half(profile, burst):
    """Fixed visibility mask, independent Q6 and image reads in each half."""
    need(len(burst) == 4, "half_length")
    p = copy(profile)
    s = p.s = copy(profile.s)
    s.eyes = tuple(mean(burst, name) for name in ("left", "right"))
    u, v = s.uv.T
    q = np.stack([f["disp_q"][v, u] for f in burst])
    valid = wire.reliable(q, np.stack([f["conf"][v, u] for f in burst]))
    n = valid.sum(0)
    need(np.all(n >= 2), "unpaired_roof_observation")
    sorted_q = np.sort(np.where(valid, q, np.uint16(65535)), axis=0)
    i = np.arange(q.shape[1])
    low = sorted_q[(n - 1) // 2, i].astype(float)
    s.code = (low + sorted_q[n // 2, i]) / 128.0 - s.cam["d_cx"]
    return p


def creases(plate, heights, rates):
    # Normal displacement on the more sensitive edge. The plane identifies
    # the surface, and two whole creases fix the height of its boundary.
    need(len(heights) == len(rates) == 2 and min(rates) > 0.0, "crease_pair")
    need(np.ptp(heights) * max(rates) <= 1.0, "inconsistent_shoulders")
    h = float(np.average(heights, weights=np.square(rates)))
    need(
        0.0 < h and abs(h - plate.height) <= 1.0 / min(rates) + 2.0 * plate.sigma_mm,
        "roof_above_plane",
    )
    return h


def observe(p, rec):
    s = p.s
    plate = plane(p)
    base, axes, size = plate.apex, plate.axes, plate.scales
    edges = []
    rec.update(
        plate_mm=plate.height,
        scatter=plate.sigma_mm,
        count=plate.counts,
        q6_error_px=plate.median_error,
        hinge_error_px=plate.hinge_error,
        edges=edges,
    )
    front = []
    for j in (0, 1):
        edges.append({})
        front.append(
            line(
                s,
                base,
                axes[2],
                axes[j],
                size[j],
                plate.height,
                max(8.0, 4.0 * plate.sigma_mm),
                details=edges[-1],
            )
        )
    height = creases(plate, front, [e["rate"] for e in edges])
    need(height < s.ground.h, "no_top_visibility")
    span = []
    for j in (0, 1):
        edges.append({})
        span.append(
            line(
                s,
                base + height * axes[2],
                axes[j],
                axes[1 - j],
                size[1 - j],
                size[j],
                0.16 * size[j],
                details=edges[-1],
            )
        )
        # Extent is unresolved when the *whole* search projects to very
        # little motion in the normal direction.
        need(edges[-1]["rate"] * size[j] > 12.0, "shallow_roof")
    dims = np.array([height, *span])
    frame = axes[[2, 0, 1]]
    pose = projective.Pose(base + 0.5 * dims @ frame, frame, dims, s.cam)
    rec.update(dimensions=dims.tolist(), shoulders=front)
    return pose


def consistent(records, projections):
    """Count all four edges, eight vertices and both eyes in every vote."""
    need(len(records) == len(projections) == 3, "unverified_roof")
    signs = [[e["sign"] for e in r["edges"]] for r in records]
    need(
        all(len(sign) == 4 and all(x in (-1, 1) for x in sign) for sign in signs)
        and signs[0] == signs[1] == signs[2],
        "inverted_roof",
    )
    xy = np.asarray(projections)
    need(xy.shape == (3, 2, 8, 2) and np.isfinite(xy).all(), "invalid_roof_projection")
    drift = float(np.max(np.linalg.norm(xy[:, None] - xy[None, :], axis=-1)))
    need(drift <= 0.50, "nonrepeatable_roof")
    return drift


class Roof(extent.Occupancy):
    def __init__(self, scene, burst, audit):
        super().__init__(scene)
        self.burst, self.audit = burst, audit
        self.reject = "unresolved_roof"

    def ends(self):
        # Do not invent a partial seed from this intervention. The normal
        # solver's partial observation is already available to the caller.
        raise ValueError(self.reject)

    def start(self):
        shots = self.burst
        records = self.audit["checks"] = []
        xy = []
        try:
            for k in range(3):
                p = self if k == 0 else half(self, shots[4 * (k - 1) : 4 * k])
                records.append({})
                pose = observe(p, records[-1])
                if k == 0:
                    full = pose
                xy.append([project(pose.points(), self.s.cam, eye) for eye in (0, 1)])
            self.audit["drift"] = consistent(records, xy)
            return full
        except ValueError as exc:
            self.reject = str(exc)[:96]
            raise


def prepare(first, cam):
    audit = {}
    shot = still_fast._prepare(first, cam, lambda scene: Roof(scene, first, audit))
    return shot, audit
