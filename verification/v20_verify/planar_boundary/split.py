"""HD development control. The new endpoints never see a LIVE exposure."""
from copy import copy

import numpy as np

from extent_diagnosis import probe
from geometry_v11.panels import need
from geometry_v11.v20 import extent, still_fast, wire
from geometry_v11.v20.perimeter.scene import mean

from . import observed


def half(profile, frames):
    """One height basis and foreground mask, separate luminance and Q6 reads."""
    need(len(frames) == 4, "not_one_half")
    p = copy(profile)
    s = p.s = copy(profile.s)
    s.eyes = tuple(mean(frames, key) for key in ("left", "right"))
    x, y = s.uv.T
    values = np.stack([f["disp_q"][y, x] for f in frames])
    flags = np.stack([f["conf"][y, x] for f in frames])
    ok = wire.reliable(values, flags)
    n = ok.sum(0)
    # Scene selects cells with >=2 reads in each half and >=5 in total.
    need(np.all(n >= 2), "missing_split_support")
    values = np.sort(np.where(ok, values, np.uint16(65535)), axis=0)
    j = np.arange(len(n))
    lo = values[(n-1)//2, j].astype(float)
    hi = values[n//2, j]
    s.code = (lo+hi)/128.-s.cam["d_cx"]
    return p


def consensus(rows):
    need(len(rows) == 3 and len({r["axis"] for r in rows}) == 1, "changed_side")
    need(len({r["sign"] for r in rows}) == 1 and rows[0]["sign"] in (-1, 1),
         "inverted_contrast")
    drift = float(np.ptp([r["location"] for r in rows]))
    # Two search steps in the quarter-pixel domain. Never slide a peak to pass.
    need(drift <= .50, "nonrepeatable_boundary")
    return drift


class Binocular(extent.Occupancy):
    """Do not store frame references on a dynamically created class."""

    def __init__(self, scene, first, audit):
        super().__init__(scene)
        self.first, self.audit = first, audit

    def ends(self):
        try:
            return super().ends()
        except ValueError as exc:
            if str(exc) != "no_supported_transition":
                raise
        first, audit = self.first, self.audit
        audit["fallback"] = True
        checks = audit["checks"] = []
        for index, frames in enumerate((first, first[:4], first[4:])):
            p = self if not index else half(self, frames)
            sides = probe.scores(p)
            record = {}
            ends = observed.recover(p, sides, evidence=record)
            checks.append(record)
            if index == 0:
                original = ends.copy()
                self.removed = [float(s["inward"]*(s["before_support"]["u"]-u))
                                for s, u in zip(sides, ends, strict=True)]
        audit["drift"] = consensus(checks)
        return original


def reader(first, audit):
    """The callback dies with its invocation, even when cyclic GC is off."""
    return lambda scene: Binocular(scene, first, audit)


def prepare(first, cam):
    """Observe once, share no predictions with the baseline or the next pose."""
    audit = {"fallback": False}
    prepared = still_fast._prepare(first, cam, reader(first, audit))
    return prepared, audit
