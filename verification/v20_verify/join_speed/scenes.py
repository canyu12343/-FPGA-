"""Procedural camera planes only. No frame reader or persistent samples."""
from types import SimpleNamespace as NS

import cv2
import numpy as np

from geometry_v11 import measure, panels
from geometry_v11.joint import lines
from geometry_v11.optics import native

CAM = dict(fx=500., fy=500., baseline_mm=55., cx=320., cy=240., d_cx=1.)


def sample(kind):
    if kind not in ("dense", "texture", "fallback", "isolated"):
        raise ValueError("unknown_fixture")
    isolation = kind == "isolated"
    size = np.array([115., 140., 115.] if isolation else
                    [220., 226., 194.] if kind == "dense" else [76., 56., 47.])
    root = np.sqrt(.5)
    axes = np.array([[0., -1., 0.], [root, 0., root], [-root, 0., root]])
    corners = (lines.COEFFICIENTS-.5)@(axes*size[:, None])+[25., 180. if isolation else 0., 850.]
    proposal = dict(measure.geometry(size[[1, 2, 0]], corners, CAM), method="facets")
    chart = native.Chart((axes[0], float(corners[0, 1])), CAM)
    uv = lines.projection(corners, CAM)
    eyes = np.full((2, 480, 640), 25, "u1")
    q = np.zeros((480, 640), "u2")
    tags = np.full_like(q, 255, "u1")
    rng = np.random.default_rng(497)
    for k, face, corner, gray in ((0, [1, 3, 7, 5], 1, 152), (1, [0, 1, 5, 4], 0, 100),
                                   (2, [0, 1, 3, 2], 0, 200)):
        if not k and not isolation:
            continue
        for eye in range(2):
            mask = np.zeros_like(q, "u1")
            cv2.fillConvexPoly(mask, np.rint(uv[eye, face]*32).astype("i"), 1, shift=5)
            y, x = np.nonzero(mask)
            eyes[eye, y, x] = gray+rng.integers(-9, 10, len(x))
            if not eye:
                ray = panels.rays(np.c_[x, y], CAM)
                expected = CAM["fx"]*CAM["baseline_mm"]*(ray@axes[k])/(corners[corner]@axes[k])
                q[y, x] = np.rint(64.*(expected+CAM["d_cx"])).astype("u2")
                tags[y, x] = k
    held = q.copy()
    observed = q > 0
    if isolation:
        # Keep both inliers and outliers in the initial roof denominator.
        y, x = np.nonzero(tags == 0)
        bad = (x+3*y) % 3 != 0
        q[y[bad], x[bad]] += 96
        y, x = np.nonzero((tags == 1) | (tags == 2))
        observed[y, x] &= ((x+3*y) % 7 == 0)
    med = np.stack([q]*3)
    pairs = np.stack([observed]*3)
    if kind == "fallback":
        pairs[1, tags == 2] = False
    if isolation:
        pairs[1, (tags == 0) & (q != held)] = False
    ev = NS(eyes=tuple(eyes), med=med, observed=(med[0], observed), pairs=pairs)
    confidence = (held > 0).astype("u1")*194
    return chart, ev, proposal, held, confidence
