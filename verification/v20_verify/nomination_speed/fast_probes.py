"""Verifier-only paired-edge scan. No build or dispatch change on import."""
from contextlib import contextmanager
import ctypes as ct
from functools import lru_cache
import os
from pathlib import Path
import subprocess
import tempfile
from unittest.mock import patch

import cv2
import numpy as np

from geometry_v11.joint import facets, lines
from geometry_v11.panels import need
from geometry_v11.v20.reentry.cold_math.binding import COMPILER, FLAGS

HERE = Path(__file__).resolve().parent
ORIGINAL_OUTLINE = facets.outlines
ORIGINAL_LINES = lines.extract
STROKES = np.arange(-6., 6.+1.e-5, .5)
RIM = np.arange(-3., 3.1, .5)
DISTANCE = (RIM[:-5]+RIM[5:])*.5
TABLE = np.minimum(1., np.arange(256)[:, None]/19.)*np.exp(-.5*DISTANCE**2)
STROKE_POSITION = np.linspace(.075, .925, 35)
RIM_POSITION = np.linspace(.035, .965, 35)[:, None]
RIM_EDGES = {j: np.array([(2, 0), (2, 3), (4, 0), (4, 5), (3, j), (5, j), (0, 1)])
             for j in (1, 7)}


@lru_cache(maxsize=64)
def _visible(bits):
    # Exactly six booleans determine the edge list. Cache only its topology.
    faces = np.frombuffer(bits, bool).reshape(2, 3)
    result = []
    for i, j in lines.TRANSITIONS:
        count = sum(faces[int(bool(k & i)), n] for n, k in enumerate(lines.BITS) if (i ^ j) != k)
        if count:
            result.append((int(i), int(j), count == 1))
    pairs = np.asarray(result, int)
    pairs.flags.writeable = False
    return pairs


def _eligible(eyes, c, cam):
    return (len(eyes) == 2 and type(c) is np.ndarray and c.shape == (8, 3)
            and c.dtype == np.float64 and np.isfinite(c).all() and c[:, 2].min() > 0.
            and all(type(cam[k]) is float for k in ("fx", "fy", "cx", "cy", "baseline_mm", "d_cx"))
            and all(type(im) is np.ndarray and im.dtype == np.uint8 and im.ndim == 2
                    and im.shape == eyes[0].shape and 0 < min(im.shape)
                    and max(im.shape) < 32767 for im in eyes))


class Probes:
    def __init__(self, library):
        p, i = ct.c_void_p, ct.c_int
        self.project = library.positions
        self.project.argtypes = [p, p, i, p, p, i, p]
        self.project.restype = i
        self.grid = library.grid
        self.grid.argtypes = [p]*4 + [i]*4 + [p]*2
        self.grid.restype = i
        self.energy = library.outline_energy
        self.energy.argtypes = [p]*3
        self.energy.restype = i

    def _centers(self, vertices, edges, cam, stroke):
        if self.project is None:
            raise RuntimeError("expired_probe_trial")
        t = STROKE_POSITION if stroke else RIM_POSITION
        v = np.require(vertices, dtype="f8", requirements=["C", "A"])
        e = np.require(edges, dtype="i8", requirements=["C", "A"])
        camera = np.array([cam["fx"], cam["fy"], cam["cx"], cam["cy"],
                           cam["baseline_mm"], cam["d_cx"]], dtype=float)
        if v.shape != (8, 3) or e.shape != (len(e), 2) or camera.shape != (6,):
            raise RuntimeError("unexpected_camera_geometry")
        pts = np.empty((2, len(e), 35, 2))
        rc = self.project(v.ctypes.data, e.ctypes.data, len(e), t.ctypes.data,
                          camera.ctypes.data, int(stroke), pts.ctypes.data)
        if rc:
            # Keep the original NumPy error policy on degenerate projections.
            a, b = v[e[:, 0], None], v[e[:, 1], None]
            t = t.reshape(-1, 1)
            return lines.projection(a*(1.-t)+b*t if stroke else a+(b-a)*t, cam)
        return pts

    def _scan(self, eyes, centers, info, same=None):
        if self.grid is None:
            raise RuntimeError("expired_probe_trial")
        n = centers.shape[1]
        h, w = eyes[0].shape
        edges = same is not None
        offsets = STROKES if edges else RIM
        m = len(offsets)
        centers, info = (np.require(a, dtype="f8", requirements=["C", "A"])
                         for a in (centers, info))
        if (centers.shape != (2, n, 35, 2) or info.shape != (2, n, 7 if edges else 2)
                or (edges and (same.shape != (n, n) or same.dtype != np.bool_
                               or not same.flags.c_contiguous))):
            raise RuntimeError("unexpected_probe_geometry")
        grid = np.empty((2, n*35, m, 2), "f")
        valid = np.empty((n, 35), bool) if edges else None
        rc = self.grid(centers.ctypes.data, info.ctypes.data, same.ctypes.data if edges else None,
                       offsets.ctypes.data, n, m, w, h, grid.ctypes.data,
                       valid.ctypes.data if edges else None)
        if rc:
            raise RuntimeError("invalid_probe_shape")
        # Same map type, image, halo, dimensions and interpolation as lines.sample.
        signal = np.empty((2, n*35, m), "u1")
        for j in (0, 1):
            cv2.remap(eyes[j], grid[j], None, cv2.INTER_LINEAR, dst=signal[j],
                      borderMode=cv2.BORDER_REPLICATE)
        return signal.reshape(2, n, 35, m), valid

    def outlines(self, chart, eyes, box):
        corners = np.asarray(box["corners"])
        if not _eligible(eyes, corners, chart.cam):
            return ORIGINAL_OUTLINE(chart, eyes, box)
        views = lines.facing(corners, chart.cam)
        need(views[0, 1:].all(), "inside_horizontal_width")
        ij = RIM_EDGES[7 if views[1, 0] else 1]
        endpoints = lines.projection(corners, chart.cam)
        dv = endpoints[:, ij[:, 1]]-endpoints[:, ij[:, 0]]
        length = np.linalg.norm(dv, axis=2)
        need(length.min() > 6., "indistinguishable_outline")
        normal = dv[..., [1, 0]]*[1., -1.]/length[..., None]
        points = self._centers(corners, ij, chart.cam, False)
        signal, _ = self._scan(eyes, points, normal)
        energy = np.empty((7, 35))
        if self.energy(signal.ctypes.data, TABLE.ctypes.data, energy.ctypes.data):
            raise RuntimeError("invalid_outline")
        mean, tip = energy.mean(1), energy[:, :10].mean(1)
        sides = mean[[1, 3]]
        cap = np.maximum(tip[[0, 2]], tip[4:6])
        base = np.minimum(mean[[0, 2]], mean[4:6])
        area = .65*mean[:6].mean()+.35*min(cap.min(), sides.min())
        return dict(mean=mean.tolist(), tips=tip.tolist(), corner=float(min(cap)),
                    boundary=float(min(sides)), short_arc=float(min(base)),
                    fold=float(mean[-1]), score=float(area))

    def extract(self, eyes, vertices, cam, radius=4.):
        if radius != 4. or not _eligible(eyes, vertices, cam):
            return ORIGINAL_LINES(eyes, vertices, cam, radius)
        pairs = _visible(lines.facing(vertices, cam).tobytes())
        if not len(pairs):
            return ORIGINAL_LINES(eyes, vertices, cam, radius)
        uv = lines.projection(vertices, cam)
        edges = pairs[:, :2]
        corners = uv[:, edges]
        vec = corners[:, :, 1]-corners[:, :, 0]
        length = np.linalg.norm(vec, axis=-1)
        normal = vec[..., [1, 0]]*[-1., 1.]/np.maximum(1., length[:, :, None])
        centers = self._centers(vertices, edges, cam, True)
        same = np.array([np.abs(normal[0]@s) > .95 for s in normal[0]])
        np.fill_diagonal(same, False)
        info = np.concatenate((normal, vec, corners[:, :, 0], length[..., None]), axis=-1)
        signal, valid = self._scan(eyes, centers, info, same)
        deriv = np.subtract(signal[..., 4:], signal[..., :-4], dtype=float)
        domain = STROKES[2:-2]
        joint = (np.minimum(abs(deriv[0]), abs(deriv[1]))*np.sign(deriv[0])
                 * (deriv[0]*deriv[1] > 0.))
        contrast = np.clip(joint/20., -1., 1.)*valid[:, :, None]
        scores = np.stack([np.maximum(0., contrast).mean(1),
                           np.maximum(0., -contrast).mean(1)], axis=1)
        scores *= np.exp(-.5*(domain[None, None]/(radius*.75))**2)
        indices = scores.reshape(len(edges), -1).argmax(1)
        first = domain[indices % len(domain)]
        polarity = np.where(indices < len(domain), 1., -1.)
        mask = abs(domain-first[:, None]) <= 1.75
        peak = np.max(joint*polarity[:, None, None]*mask[:, None], axis=-1)
        keep = valid & (peak > 5.)
        weights = np.maximum(deriv*polarity[None, :, None, None], 0.)**2
        weights *= (abs(domain-first[:, None]) <= 2.)[None, :, None]
        offset = (weights@domain)/np.maximum(lines.EPS, weights.sum(-1))
        keep &= abs(offset[0]-offset[1]) < 1.25
        midpoint = offset.mean(0)
        keep &= abs(midpoint-first[:, None]) <= 1.45
        soft = np.minimum(1., peak/20.)*keep
        strength, paired = soft.mean(1), keep.mean(1)
        enabled = (paired >= .37) & (strength > .18)
        need(np.count_nonzero(enabled) >= 3, "too_few_optical_lines")
        a, b = np.nonzero(keep & enabled[:, None])
        target = centers[:, a, b]+normal[:, a]*offset[:, a, b, None]
        effective = np.clip(length.min(0)/8., 1., 14.)
        outer = pairs[:, 2].astype(bool)
        sigma = np.where(outer, .60, .85)
        spread = sigma[a]*np.sqrt(len(STROKE_POSITION)/(effective[a]*np.maximum(.1, soft[a, b])))
        return lines.Lines(edges[a], target, spread, strength, outer, paired)

    @contextmanager
    def enabled(self):
        """Only in an isolated serial experiment, around one nomination branch."""
        if self.grid is None or lines.extract is not ORIGINAL_LINES or facets.outlines is not ORIGINAL_OUTLINE:
            raise RuntimeError("invalid_probe_scope")
        with patch.object(lines, "extract", self.extract), patch.object(facets, "outlines", self.outlines):
            yield


@contextmanager
def trial():
    from _ctypes import FreeLibrary
    source = HERE/"probe_grid.cpp"
    if os.name != "nt" or not COMPILER.is_file() or source.resolve() != source:
        raise RuntimeError("local_compiler_missing")
    with tempfile.TemporaryDirectory(dir=HERE, prefix="trial_") as folder:
        dll = Path(folder)/"probes.dll"
        subprocess.run([COMPILER, *FLAGS, source, "-o", dll], cwd=folder,
                       env=dict(os.environ, TEMP=folder, TMP=folder, TMPDIR=folder),
                       check=True, timeout=30, creationflags=subprocess.CREATE_NO_WINDOW)
        library = ct.CDLL(str(dll))
        try:
            probes = Probes(library)
            try:
                yield probes
            finally:
                probes.grid = probes.energy = probes.project = None
        finally:
            FreeLibrary(library._handle)
