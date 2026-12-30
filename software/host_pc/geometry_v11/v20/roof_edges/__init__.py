"""Height plane and back edges of a stationary, gravity-aligned carton.

The side hinge and both wall directions come from measured Q6. A visible
roof gives a separate way to measure the extent of each wall when the
far vertical silhouette blends into the ground. Never extrapolate from
the size of an earlier view. In particular, no previous pose, orientation,
known height, scene tag or model is an argument of this observation.
"""

from dataclasses import dataclass

import cv2
import numpy as np

from ...panels import need


@dataclass(frozen=True)
class Plane:
    apex: np.ndarray
    axes: np.ndarray
    scales: np.ndarray
    counts: tuple
    median_error: float
    height: float
    sigma_mm: float
    hinge_error: float


def plane(profile):
    """Recover elevation from an interior plateau, not the highest point."""
    p, s = profile, profile.s
    theta, hinge, d, error, _ = p.rib([p.l, p.h])
    a, b = np.cos(theta), np.sin(theta)
    axes = np.array([[-a, 0.0, b], [b, 0.0, a], [0.0, -1.0, 0.0]]) @ p.basis
    apex = np.array([hinge * p.b / d, s.ground.h, s.fb / d]) @ p.basis
    sizes = np.array(p.spans(p.l, p.h, theta, hinge, d)[:2])
    need(np.isfinite(sizes).all() and np.min(sizes) > 0.0, "no_footprint")
    code = s.code
    coordinates = (s.rays * (s.fb / code[:, None]) - apex) @ axes.T
    relative = coordinates[:, :2] / sizes
    at = np.flatnonzero(
        np.all((relative > 0.12) & (relative < 0.88), axis=1)
        & (coordinates[:, 2] > 0.0)
        & (coordinates[:, 2] < s.ground.h)
    )
    need(len(at) >= 32, "roof_no_area")
    # If the top is parallel to the support its disparity is
    # fb*(-r.n)/(h-H). Work in observed pixels so far noise is not
    # mistaken for a world-space spread, with one vote per material tile.
    roof = s.fb * (-s.rays[at] @ s.ground.n)
    codes = code[at]
    gap = roof / codes
    need(np.min(gap) > 0.0, "roof_facing")
    cells = (4 * relative[at]).astype(int)
    index = cells[:, 0] * 4 + cells[:, 1]
    occupied, counts = np.unique(index, return_counts=True)
    anchors = np.asarray(
        [np.median(gap[index == g]) for g, n in zip(occupied, counts) if n >= 3]
    )
    need(len(anchors) >= 6, "roof_unobserved_cells")

    def median(v):
        return float(np.median(v))

    distance = median(anchors)
    for width in (1.0, 0.5, 0.25, 0.25):
        err = roof / distance - codes
        good = np.abs(err) < width
        support = np.bincount(index[good], minlength=16)
        need(np.count_nonzero(support >= 2) >= 6 and good.sum() >= 24, "roof_sparse")
        w = good / np.maximum(1, support[index]) / (1.0 + (err / 0.12) ** 2)
        distance = float((w * roof * roof).sum() / (w * roof * codes).sum())
    err = roof / distance - codes
    good = abs(err) < 0.25
    hits = np.bincount(index[good], minlength=16).reshape(4, 4)
    # A continuous strip on a single wall cannot witness the roof.
    need(
        good.mean() > 0.45
        and np.count_nonzero((hits >= 2).any(0)) >= 3
        and np.count_nonzero((hits >= 2).any(1)) >= 3,
        "roof_too_local",
    )
    H = s.ground.h - distance
    sigma = median(abs(gap[good] - distance)) * 1.4826
    need(H > 0 and min(H, distance) > 3.0 * sigma and error < 0.25, "roof_unresolved")
    return Plane(
        apex,
        axes,
        sizes,
        (int(good.sum()), int(len(gap)), int(np.sum(hits >= 2))),
        median(abs(err[good])),
        float(H),
        sigma,
        float(error),
    )


def project(points, cam, eye):
    z = points[..., 2]
    need(z.min() > 60.0, "behind_camera")
    px = (points[..., :2] - [eye * cam["baseline_mm"], 0.0]) * [cam["fx"], cam["fy"]]
    return px / z[..., None] + [cam["cx"] - eye * cam["d_cx"], cam["cy"]]


def edge_signals(s, anchor, forward, cross, length, values):
    """Project a physical line to each eye, then compare along its normal.

    'cross' follows the edge and 'forward' moves the edge. The far
    boundary moves along the roof. A front shoulder moves vertically.
    Subtract local intensities rather than comparing absolute brightness.
    """
    t = length * np.linspace(0.14, 0.86, 64)
    pts = anchor + forward * values[:, None, None] + cross * t[:, None]
    result, normal_rate = [], []
    for eye, im in enumerate(s.eyes):
        xy = project(pts, s.cam, eye)
        vec = xy[:, -1] - xy[:, 0]
        norm = np.linalg.norm(vec, axis=1)
        need(norm.min() > 16.0, "short_roof_line")
        n = np.column_stack((-vec[:, 1], vec[:, 0])) / norm[:, None]
        speed = np.diff(xy[:, 32], axis=0) / np.diff(values)[:, None]
        rate = (speed * n[:-1]).sum(1)
        need(
            np.min(abs(rate)) > 1.0e-3 and (rate * rate[0] > 0.0).all(),
            "degenerate_roof",
        )
        n *= np.sign(rate[0])
        normal_rate.append(abs(rate))
        # Small and large stencil normal differences must agree. No
        # borders, wrapped coordinates or padded samples are accepted.
        stencil = np.array([-2.5, -1.0, 1.0, 2.5])
        uv = xy[:, :, None, :] + n[:, None, None, :] * stencil[:, None]
        need(
            np.all((uv >= 1.0) & (uv < np.array(im.shape[::-1]) - 2.0)), "clipped_roof"
        )
        values_2d = cv2.remap(
            im, uv.reshape(len(values), -1, 2).astype("f"), None, cv2.INTER_LINEAR
        )
        vals = values_2d.reshape(len(values), len(t), 4).astype(np.float32, copy=False)
        result.append(
            np.stack((vals[..., 2] - vals[..., 1], vals[..., 3] - vals[..., 0]), 1)
        )
    return np.stack(result), np.stack(normal_rate)


def line(s, anchor, forward, cross, length, center, radius, *, details=None):
    """Find an isolated subpixel peak seen independently by both eyes."""
    need(
        np.isfinite([radius, center, length]).all()
        and radius > 0
        and center > 0.0
        and length > 0.0,
        "invalid_search",
    )
    # Sample in a projected fraction of a pixel. Derive search size from
    # the calibrated projection and aperture, never a nominal box class.
    mid = anchor + forward * center + cross * (0.5 * length)
    speed = np.linalg.norm(
        project(np.array([mid + forward]), s.cam, 0) - project(mid[None], s.cam, 0)
    )
    count = int(np.clip(np.ceil(radius * speed * 4), 24, 192))
    values = center + np.linspace(-radius, radius, 2 * count + 1)
    g, rates = edge_signals(s, anchor, forward, cross, length, values)
    bands = g.reshape(2, len(values), 2, 4, 16)
    # Clip extreme text contrast inside each band before aggregation.
    level = np.mean(np.clip(bands, -64.0, 64.0), axis=4)
    sign = np.sign(np.mean(level, axis=(0, 2, 3)))
    signed = level * sign[None, :, None, None]
    support = (signed.min(axis=(0, 2)) > 0).sum(1)
    curve = np.median(signed, axis=3).mean(2)
    merit = np.minimum(curve[0], curve[1])
    good = (merit > 0) & (support >= 3)
    # A photometric change spanning all four bands in one camera, but
    # absent in the other, must not localize a rear edge.
    peaks = (
        np.flatnonzero(
            (merit[1:-1] > merit[:-2]) & (merit[1:-1] >= merit[2:]) & good[1:-1]
        )
        + 1
    )
    need(len(peaks) > 0, "no_shared_edge")
    best = peaks[merit[peaks].argmax()]
    rate = float(np.min(np.median(rates, axis=1)))
    separate = np.abs(values[peaks] - values[best]) * rate >= 3.0
    competitor = float(np.max(merit[peaks[separate]], initial=0.0))
    close = np.flatnonzero(np.abs(values - values[best]) * rate <= 2.0)
    loc = close[curve[:, close].argmax(1)]
    disparity_error = float(np.ptp(values[loc]) * rate)
    if details is not None:
        details.update(
            offset=float(values[best] - center),
            amp=float(merit[best]),
            other=competitor,
            eyes_px=disparity_error,
            rate=rate,
            support=int(support[best]),
            sign=int(sign[best]),
        )
    need(
        merit[best] > 8.0
        and merit[best] > 1.25 * competitor
        and np.all((loc > close[0]) & (loc < close[-1]))
        and disparity_error <= 1.0,
        "ambiguous_roof_edge",
    )
    x, y, z = merit[best - 1 : best + 2]
    return float(
        values[best] + 0.5 * (x - z) / (x - 2 * y + z) * (values[1] - values[0])
    )
