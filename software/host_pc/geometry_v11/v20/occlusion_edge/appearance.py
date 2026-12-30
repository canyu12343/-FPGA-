"""Foreground extrapolation and three matched hypotheses about the background."""
from dataclasses import dataclass

import numpy as np

from ...panels import need
from .region import PROBE
from .evidence import NEAR, bounds


METHODS = ("ramp", "transfer", "shuffle")
SWATCH = np.arange(9, 19)
OUTER = -NEAR[::-1]
NOISE = 4.  # brightness units, robust scale for the local profile
KEY = ("left", "right")


def read(frames, eye, x, y):
    """Sparse interpolation only. No resampled image or altered depth map."""
    i = np.floor(x).astype(int)
    j = np.ceil(x).astype(int)
    bounds(i, y)
    bounds(j, y)
    out = np.zeros_like(x, dtype=float)
    t = x-i
    for frame in frames:
        image = frame[KEY[eye]]
        out += image[y, i]*(1.-t)+image[y, j]*t
    return out/len(frames)


def loss(d):
    return np.hypot(d, NOISE)-NOISE


def trend(samples, offsets):
    """Row-specific affine nuisance fitted away from all mixed pixels."""
    u = offsets-offsets.mean()
    slope = (samples @ u)/(u@u)
    centre = samples.mean(axis=-1)[..., None]
    value = centre + slope[..., None]*(PROBE-offsets.mean())
    scatter = np.median(abs(centre+slope[..., None]*u-samples))
    return value, scatter


@dataclass(frozen=True)
class Radiometry:
    gain: float
    offset: float

    def predict(self, raw):
        return self.gain*raw+self.offset

    @classmethod
    def fit(cls, source, target):
        x, y = source.ravel(), target.ravel()
        need(min(x.std(), y.std()) >= NOISE, "untextured_background")
        design = np.c_[x-x.mean(), np.ones(len(x))]
        weights = np.ones(len(x))
        for _ in range(4):
            t = design.T*weights
            theta = np.linalg.solve(t@design, t@y)
            weights = 1./np.hypot(1., (design@theta-y)/NOISE)
        a = float(theta[0])
        need(.5 <= a <= 2., "radiometry_conflict")
        return cls(a, float(theta[1]-a*x.mean()))


@dataclass(frozen=True, repr=False)
class Data:
    observed: np.ndarray
    inside: np.ndarray
    backgrounds: dict
    correlation: float

    @classmethod
    def build(cls, region, frames, plane, ids, light=None):
        y = region.y[ids, :, None]
        t = region.target

        def target(offsets):
            return read(frames, t, region.sites(t, offsets)[ids], y)

        def source(offsets, shift=0.):
            x = plane.source(t, region.sites(t, offsets)[ids], y)
            return read(frames, 1-t, x+shift, y)

        # Learn one affine camera response in jointly visible background only.
        far, other = target(SWATCH), source(SWATCH)
        if light is None:
            light = Radiometry.fit(other, far)
        need(min(far.std(), other.std()) >= NOISE, "held_texture_absent")
        corr = float(np.corrcoef(far.ravel(), other.ravel())[0, 1])
        need(corr >= .65, "background_not_transferred")
        aligned = loss(far-light.predict(other)).mean()
        for dx in (-2., 2.):
            rival = loss(far-light.predict(source(SWATCH, dx))).mean()
            need(aligned < rival, "competing_background")
        # These four samples and their foreground counterparts are common
        # across arms. No mixed pixel enters either brightness extrapolation.
        inside, scatter = trend(target(NEAR), NEAR)
        ramp, _ = trend(target(OUTER), OUTER)
        need(scatter <= NOISE and ((inside > 1.) & (inside < 254.)).mean() >= .75,
             "unpredictable_foreground")
        observed = target(PROBE)
        transfer = light.predict(source(PROBE))
        need(np.median(abs(transfer-inside)) >= 2.*NOISE, "weak_reveal_contrast")
        need(len(ids) >= 2 and ((observed > 1.) & (observed < 254.)).mean() >= .75,
             "unusable_edge")
        # Derangement inside the current fold, preserving radiometry,
        # texture distribution, and the candidate-independent pixel stencil.
        shuffle = np.roll(transfer, len(ids)//2, axis=0)
        return cls(observed, inside, dict(ramp=ramp, transfer=transfer, shuffle=shuffle),
                   corr), light

    def costs(self, alpha, method):
        bg = self.backgrounds[method]
        error = (bg-self.observed)[..., None]+alpha*(self.inside-bg)[..., None]
        return loss(error).mean(axis=(1, 2))
