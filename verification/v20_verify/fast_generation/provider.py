"""Offline A/B only. Ordinary grouped walls, with existing verified VGA kernels."""
import cv2
import numpy as np

from geometry_v11 import field_edges, measure
from geometry_v11.panels import need
from geometry_v11.v19 import cold_groups, cold_seed, cold_sides
from geometry_v11.v20.reentry import cold_math, rim_native
from geometry_v11.v20.reentry.cold_math import adapters
from geometry_v11.v20.reentry.rim_native import angles, scans


class _Search(angles.Search):
    def transitions(self, cols, mode):
        # Ordinary wall scan. The supplementary peaks() uses a different pad,
        # disparity sweep, region split and peak separation, so never call it.
        chart = self.chart
        x0, x1 = mode.span
        h, d = mode.height, mode.disparity
        pad = max(38., .38*(x1-x0), 1.44*d*h/chart.B)
        grid = np.arange(round(x0-pad)-4, round(x1+pad)+4, .5)
        ids = mode.columns
        disp = np.interp(grid, cols.x[ids], np.clip(cols.disparity[ids], d*.85, d*1.15))
        disp = cv2.GaussianBlur(disp[None], (41, 1), 6.)[0]
        levels = chart.h-h*np.linspace(.10, .90, 51)
        need(4 < len(grid) < 32767, "invalid_probe")
        if (grid.ndim != 1 or disp.shape != grid.shape or levels.shape != (51,)
                or any(a.dtype != np.float64 or not a.flags.c_contiguous or not a.flags.aligned
                       for a in (grid, disp, levels))):
            raise RuntimeError("primary_column_layout")
        scores = np.zeros(len(grid)-4)
        rc = self.scans.lib.rim_transitions(
            *self.scans.stereo, grid.ctypes.data, disp.ctypes.data, levels.ctypes.data,
            chart.B, len(grid), 0, scores.ctypes.data)
        if rc == 2:
            need(False, "chart_behind_camera")
        if rc:
            raise RuntimeError("primary_projection_model")
        return field_edges.peak_list(scores, grid[2:-2], scores > .06, 2., 12)

    def strips(self, profile, height):
        if not (height > 0. and np.isfinite(height) and profile.peak > 0.):
            raise RuntimeError("primary_strip_scope")
        x = np.linspace(profile.left, profile.right, 62)[3:-3]
        points, front, back = angles.contours(self.chart, profile, x)
        rays = x, front, back
        if any(a.shape != (56,) or a.dtype != np.float64 or not a.flags.c_contiguous
               or not a.flags.aligned for a in rays):
            raise RuntimeError("primary_strip_layout")
        # Keep both calls, in this order, even when the first response is weak.
        roof = self.boundary(rays, profile, height, True)
        foot = self.boundary(rays, profile, height, False)
        return points, (roof, foot)

    def evaluate(self, merit, profile, height):
        points, ((roof, y1), (foot, y0)) = self.strips(profile, height)
        need(min(roof, foot) > .18, "no_consistent_boundaries")
        box = self.box(points, y0, y0-y1)
        outline = self.scans.outline(box)
        merit *= roof*foot*(.15+outline["score"])**2
        return merit, profile, box, outline


class Grouped:
    """Use as a per-call provider only for the attached E99 native primary."""
    accumulate = staticmethod(cold_sides.accumulate)

    def __init__(self, worker, kernels):
        if type(worker) is not rim_native._Worker or kernels is None or kernels is not cold_math.load():
            raise RuntimeError("primary_missing_kernels")
        self.worker, self.kernels = worker, kernels

    def search(self, chart, eyes):
        scan = getattr(chart, "nomination_strip", None)
        if (type(chart) is not cold_seed.Nomination or "cold_delta" in vars(chart)
                or "cold_columns" in vars(chart) or "cold_rims" in vars(chart)
                or getattr(scan, "func", None) is not adapters._scan
                or scan.args != (self.kernels.strip_boundary,) or scan.keywords
                or len(eyes) != 2 or not all(
                    type(a) is np.ndarray and a.shape == (480, 640) and a.dtype == np.uint8
                    and a.flags.c_contiguous and a.flags.aligned for a in eyes)):
            raise RuntimeError("primary_provider_mismatch")
        optical = scans.Scans(self.worker.lib, chart, tuple(eyes))
        return _Search(chart, optical, self.kernels.strip_boundary)

    def hypotheses(self, chart, eyes, columns, limit=10):
        search = self.search(chart, eyes)
        rough = []
        for mode in cold_groups.modes(columns):
            try:
                peaks = search.transitions(columns, mode)
                triples = cold_groups.triples(chart, columns, mode, peaks)
            except measure.NUMERIC:
                continue
            for triple in triples:
                try:
                    rough.append(search.evaluate(*triple))
                except measure.NUMERIC:
                    continue
        found = []
        for row in sorted(rough, key=lambda v: -v[0]):
            if not any(np.max(abs(p[1].edges-row[1].edges)) < 2. for p in found):
                found.append(row)
                if len(found) >= limit:
                    break
        return found
