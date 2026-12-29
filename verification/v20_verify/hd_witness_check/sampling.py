"""Counterfactual address audit only. No fit, file reader, or release policy."""
from collections.abc import Mapping
from itertools import combinations
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[3]/"software/host_pc"))
import cv2
import numpy as np
from geometry_v11 import panels
from geometry_v11.joint import lines
from geometry_v11.v20 import hd_probe as hd, wire
from geometry_v11.v20.upright import window


def _addresses(quad, full):
    """Original two footprints, in original order, immediately before linspace."""
    if full:
        lo = np.ceil(quad.min(0)).astype(int)
        hi = np.floor(quad.max(0)).astype(int)
        y, x = np.mgrid[lo[1]:hi[1]+1, lo[0]:hi[0]+1]
        inside = window.within(quad, x, y, 5., 5.)
        return x[inside], y[inside]
    lo = np.floor(quad.min(0)).astype(int)-1
    w, h = np.ceil(quad.max(0)).astype(int)-lo+2
    patch = np.zeros((h, w), "u1")
    cv2.fillConvexPoly(patch, np.rint((quad-lo)*32).astype("i"), 1, shift=5)
    dist = cv2.distanceTransform(patch, cv2.DIST_L2, 3)
    if dist.max() < 3.:
        return np.empty(0, int), np.empty(0, int)
    y, x = np.nonzero(dist >= min(7., max(2., .45*dist.max())))
    return x+lo[0], y+lo[1]


def _domain(box, c, k, full):
    pts = np.asarray(box["corners"])
    axes, lengths = lines.basis(pts)
    visible = lines.facing(pts, c)[:, k]
    if not visible.any():
        return None
    bit = lines.BITS[k]
    a, b = lines.BITS[lines.BITS != bit]
    start = bit if visible[1] else 0
    ids = start + np.array([0, a, a+b, b])
    x, y = _addresses(np.asarray(box["left"])[ids], full)
    rays = panels.rays(np.c_[x, y], c)
    inv = (rays @ axes[k])/(axes[k] @ pts[start])
    predicted = c["fx"]*c["baseline_mm"]*inv+c["d_cx"]
    if full:
        ok = window.within(np.asarray(box["right"])[ids], x-np.rint(predicted), y, 6., 5.)
        x, y, inv, rays, predicted = x[ok], y[ok], inv[ok], rays[ok], predicted[ok]
    local = ((rays/inv[:, None]-pts[start]) @ axes.T)/lengths
    cells = np.clip((local[:, np.arange(3) != k]*4.).astype(int), 0, 3)
    return hd._Face(k, y, x, predicted, cells[:, 0]*4+cells[:, 1])


def _crosscheck(face, original, count):
    n = 0 if face is None else len(face.x)
    panels.need(n == count and (original is None) == (n < 12), "changed_footprint")
    if n < 12:
        return
    ids = np.rint(np.linspace(0., n-1, min(768, n))).astype(int)
    panels.need(all(np.array_equal(getattr(face, k)[ids], getattr(original, k))
                    for k in ("x", "y", "cells")) and
                np.allclose(face.expected[ids], original.expected, rtol=0., atol=1.e-10),
                "changed_probe_sampling")


def _phase(face, selected):
    """Largest residue imbalance. Address only, selected before inspecting Q6."""
    worst = {"gap": -1.}
    for period in (2, 3, 4, 5, 6, 7, 8):
        for dx, dy in ((1, 0), (0, 1), (1, 1), (1, -1)):
            a, b = (np.bincount((dx*f.x+dy*f.y) % period, minlength=period)
                    for f in (face, selected))
            gap = float(np.max(np.abs(a/a.sum()-b/b.sum())))
            if gap > worst["gap"]:
                worst = dict(gap=gap, dx=dx, dy=dy, period=period,
                             population=a.tolist(), sampled=b.tolist())
    return worst


def _verify_held(held):
    panels.need(len(held) == 3, "three_live_only")
    for f in held:
        panels.need(isinstance(f, Mapping) and set(f) == {"disp_q", "conf"}, "live_fields_only")
        q, c = f["disp_q"], f["conf"]
        panels.need(type(q) is type(c) is np.ndarray and q.shape == c.shape == hd.HD
                    and q.dtype == np.uint16 and c.dtype == np.uint8
                    and not np.any(c & (255 ^ wire.CONF_LIVE))
                    and not np.any((q >= 6144) & (q != 65535)), "invalid_live")
    for a, b in combinations(held, 2):
        panels.need(not any(np.shares_memory(a[name], b[name]) for name in a), "replayed_live")


def audit(model, cam, held, *, axis=0):
    """Compare the same face's native samples with its whole eligible set.

    Caller owns immutable proposal, LIVE provenance, order and independent
    timestamps. The uncapped count is descriptive only and cannot rescue a veto.
    """
    panels.need(type(axis) is int and 0 <= axis <= 2, "wrong_axis")
    c = hd.camera(cam, require_hd=True)
    box = hd.geometry(model, c)
    old = hd.prepare_q6(c, model)
    full, counts = window.support(model, c)
    report = dict(diagnostic_only=True, axis=axis)
    scans = []
    for name, probe in (("old", old), ("full", full)):
        face = _domain(box, c, axis, name == "full")
        orig = next((f for f in probe.faces if f.axis == axis), None)
        n = 0 if face is None else len(face.x)
        _crosscheck(face, orig, counts.get(axis, 0) if name == "full" else n)
        row = report[name] = dict(eligible=n, frames=[])
        if orig is not None:
            row["max_phase_gap"] = _phase(face, orig)
            scans.append((face, orig, row))
    _verify_held(held)
    for f in held:
        q = f["disp_q"]
        use = wire.reliable(q, f["conf"])
        for face, orig, row in scans:
            a = orig.inspect(q, use, c["d_cx"])
            b = face.inspect(q, use, c["d_cx"])
            row["frames"].append(dict(sampled=a, population=b,
                                      conflict_changed=a["conflict"] != b["conflict"],
                                      support_changed=a["ok"] != b["ok"]))
    return report
