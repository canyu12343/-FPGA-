"""Offline paired-wall candidates from eight rectified FPGA packets.

The public entry takes only a calibration, frame pixels, and optional
clean background objects. No series number, nominal size or pose data.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from udp_contest_v9 import reliable
from . import bench_plane, field_backdrop, field_corner as wall, field_edges as edges
from . import field_support, field_rim, measure, panels
from .panels import need


def witness(corners, frames, cam, faces=("left", "right")):
    """Challenge each measured face using repeated native returns in both halves.

    A wall with millimetres inferred solely by extending its neighbour
    must not satisfy this test. No intensity interpolation or morphology
    is used to create supporting depth.
    """
    need(len(frames) == 8, "eight_native_frames_required")
    s = np.asarray(corners, float)
    need(s.shape == (8, 3) and np.isfinite(s).all(), "invalid_vertices")
    axes = {"left": ([0, 1, 3, 2], 4), "right": ([0, 1, 5, 4], 2),
            "top": ([1, 3, 7, 5], 1)}
    out = {}
    for name in faces:
        ids, opposite = axes[name]
        pts, normal = s[ids], panels.unit(s[opposite]-s[0])
        poly = panels.project(pts, cam)
        patch = np.zeros(frames[0]["disp_q"].shape, "u1")
        cv2.fillConvexPoly(patch, np.rint(poly).astype("i"), 1)
        interior = cv2.erode(patch, np.ones((9, 9), "u1"), borderValue=0)
        y, x = np.nonzero(interior)
        need(len(x) >= 64, name+"_face_unresolved")
        rays = panels.rays(np.column_stack((x, y)), cam)
        distance = float(pts[0]@normal)
        need(abs(distance) > 1., "grazing_plane")
        inverse_z = rays@normal/distance
        need(np.all(inverse_z > 0.), "behind_camera")
        expected = cam["fx"]*cam["baseline_mm"]*inverse_z+cam["d_cx"]
        q, c = (np.stack([f[k][y, x] for f in frames]) for k in ("disp_q", "conf"))
        errors = abs(q.astype(float)/64.-expected)
        ok = reliable(q, c) & ((c & 192) == 192)
        parts = []
        for sub in (slice(4), slice(4, None)):
            eligible = ok[sub].sum(0) >= 2
            hit = (ok[sub] & (errors[sub] < .75)).sum(0) >= 2
            cells = np.unique((y[hit]//11)*patch.shape[1]+x[hit]//11)
            need(hit.sum() >= 24 and len(cells) >= 4, name+"_native_sparse")
            frac = float(hit.sum()/eligible.sum())
            med = float(np.median(errors[sub][ok[sub] & eligible]))
            need(frac > .5 and med < .5, name+"_native_conflict")
            parts.append(dict(native=int(eligible.sum()), matches=int(hit.sum()),
                              cells=len(cells), fraction=frac, median_px=med))
        out[name] = parts
    return out


class Background(field_backdrop.Backdrop):
    def __init__(self, frames, cam):
        super().__init__(frames, cam)
        self.depth = wall.observed(frames)


@dataclass(frozen=True)
class Match:
    lights: tuple
    mask: np.ndarray
    proof: dict
    depth: tuple


def match(blanks, data, cam, plane):
    """Select once by held-out background alignment, never by the resulting box."""
    best, cost = None, np.inf
    for old in blanks:
        try:
            aligned, mask, proof = old.align(data, cam, plane)
            p90 = max(s["p90_px"] for s in proof["eyes"])
            if p90 >= cost:
                continue
            light = tuple(bench_plane.Eye(old_image).light(current)
                          for old_image, current in zip(aligned, data[:2], strict=True))
            best, cost = Match(light, mask, proof, old.depth), p90
        except measure.NUMERIC:
            continue
    need(best is not None, "no_stationary_reference")
    return best


def two_walls(chart, frames, eyes, cloud, lights=None):
    """Require independent support from two eyes and both time halves."""
    cols, rise = wall.columns(cloud)
    first, _ = wall.fit(cols, chart.F)
    choices = edges.borders(chart, cloud, first, rise, eyes, lights)
    need(all(len(s) == 1 or s[1][1] < .85*s[0][1] for s in choices), "ambiguous_upright")
    profile, initial_px = wall.fit(cols, chart.F, [s[0][0] for s in choices])
    pts = profile.position(chart.F, chart.B)
    height, score = edges.roof(chart, eyes, lights, pts, rise*pts[1, 1]/chart.F)
    refined, height, fit = edges.refine(chart, eyes, cols, profile, height)
    box = chart.box(refined, height)
    faces = witness(box["corners"], frames, chart.cam)
    return box, dict(native=faces, fit=fit, initial_median_px=initial_px,
                     columns=len(cols[0]), roof_score=float(score),
                     verticals=[float(s[0][1]) for s in choices])


def solve(frames, cam, backgrounds):
    table, _, support = field_support.estimate(frames, cam)
    chart = wall.Chart(table, cam)
    data = field_rim.data8(frames)
    scene = match(backgrounds, data, cam, support)
    cloud = wall.foreground(chart, frames, data, scene.lights, scene.mask,
                            scene.depth, np.asarray(scene.proof["matrix"]))
    box, proof = two_walls(chart, frames, data[:2], cloud, scene.lights)
    proof["alignment"] = scene.proof
    return box, proof
