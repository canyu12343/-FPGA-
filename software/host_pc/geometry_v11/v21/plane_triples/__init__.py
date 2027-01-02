"""Pure-NumPy fast generator for optical support-plane RANSAC 3-ray candidates.

Equivalent to the triple determinant gate, 3x3 linear solve, and ground
normal/distance filter in ``optics/support.py:seed()``:
    det_keep = abs(np.linalg.det(rays[ids])) > 0.01
    norm = np.linalg.solve(rays[ids[det_keep]], d[ids[det_keep], None])[:, :, 0]
    size = np.linalg.norm(norm, axis=1)
    keep = (
        (norm[:, 1] > 0.45 * size)
        & (norm[:, 2] > 0.04 * size)
        & (abs(norm[:, 0]) < 0.45 * size)
        & (size > fb / 4500.0)
        & (size < fb / 60.0)
    )

Uses the exact differential 2x2 closed-form solve for rays ``[a, b, 1]`` and
selectively falls back to ``np.linalg.det`` / ``np.linalg.solve`` only on
triples near any gate threshold, near-degenerate/ill-conditioned, or with
uncertain float64->float32 rounding.
"""
from __future__ import annotations

import math
import numpy as np

__all__ = ["candidates"]

_EPS64 = float(np.finfo(np.float64).eps)
_DET_THRESH = 0.01


def _empty_result() -> tuple[np.ndarray, np.ndarray]:
    return np.empty(0, dtype=np.intp), np.empty((0, 3), dtype=np.float64)


def candidates(
    rays: np.ndarray,
    d: np.ndarray,
    ids: np.ndarray,
    fb: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Generate filtered ground-plane candidates from 3-ray index triples.

    Parameters
    ----------
    rays : np.ndarray, shape (P, 3), dtype float64
        Calibrated homogeneous image rays ``[a, b, 1.0]``.
    d : np.ndarray, shape (P,), floating dtype
        Valid finite disparity vector matching ``rays``.
    ids : np.ndarray, shape (M, 3), integer dtype (e.g. np.intp)
        Point-index triples into ``rays`` / ``d``.
    fb : float
        Positive finite ``fx * baseline_mm`` camera factor.

    Returns
    -------
    raw_ids : np.ndarray, shape (K,), dtype np.intp
        Original row indices in ``ids`` that survive all gates, in original order.
    planes : np.ndarray, shape (K, 3), dtype float64 (C-contiguous)
        Corresponding solved plane coefficients ``[n0, n1, n2]``.
    """
    if (
        not isinstance(rays, np.ndarray)
        or not isinstance(d, np.ndarray)
        or not isinstance(ids, np.ndarray)
    ):
        raise TypeError("rays, d, and ids must all be numpy.ndarray instances")

    if rays.ndim != 2 or rays.shape[1] != 3 or rays.dtype != np.float64:
        raise ValueError(f"Expected rays shape (P, 3) float64, got {rays.shape} {rays.dtype}")

    n_pts = int(rays.shape[0])
    if d.ndim != 1 or d.shape[0] != n_pts or not np.issubdtype(d.dtype, np.floating):
        raise ValueError(
            f"Expected d shape ({n_pts},) floating array, got {d.shape} {d.dtype}"
        )

    if (
        ids.ndim != 2
        or ids.shape[1] != 3
        or ids.dtype == np.bool_
        or not np.issubdtype(ids.dtype, np.integer)
    ):
        raise ValueError(
            f"Expected ids shape (M, 3) integer array, got {ids.shape} {ids.dtype}"
        )

    if isinstance(fb, (bool, np.bool_)) or not isinstance(fb, (int, float, np.number)):
        raise TypeError(f"Expected positive finite scalar fb, got {type(fb).__name__}")
    fb_f = float(fb)
    if not math.isfinite(fb_f) or fb_f <= 0.0:
        raise ValueError(f"Expected finite fb > 0, got {fb_f}")

    n_tri = int(ids.shape[0])
    d64 = np.ascontiguousarray(d, dtype=np.float64)

    if n_pts == 0:
        if n_tri > 0:
            raise ValueError("ids is non-empty while rays is empty")
        return _empty_result()

    a = np.ascontiguousarray(rays[:, 0])
    b = np.ascontiguousarray(rays[:, 1])
    a_max = float(np.abs(a).max())
    b_max = float(np.abs(b).max())
    d_max = float(np.abs(d64).max())
    if not (math.isfinite(a_max) and math.isfinite(b_max) and math.isfinite(d_max)):
        raise ValueError("rays and d must contain only finite values")
    if not bool(np.all(rays[:, 2] == 1.0)):
        raise ValueError("Every row of rays must have rays[:, 2] == 1.0")

    if n_tri == 0:
        return _empty_result()

    if int(ids.min()) < 0 or int(ids.max()) >= n_pts:
        raise ValueError(f"ids contains index outside [0, {n_pts - 1}]")

    # Single transposed copy for contiguous column gathering of triples.
    i0, i1, i2 = np.ascontiguousarray(ids.T, dtype=np.intp)

    a0 = a[i0]
    b0 = b[i0]
    u1 = a[i1]
    u1 -= a0
    v1 = b[i1]
    v1 -= b0
    u2 = a[i2]
    u2 -= a0
    v2 = b[i2]
    v2 -= b0

    with np.errstate(over="ignore", invalid="ignore"):
        det = u1 * v2
        tmp = u2 * v1
        det -= tmp
        abs_det = np.abs(det, out=tmp)

        r_max = max(1.0, a_max, b_max)
        r2 = r_max * r_max
        det_margin = 512.0 * _EPS64 * r2

        keep1 = abs_det > _DET_THRESH
        if not math.isfinite(det_margin):
            near_det = np.ones(n_tri, dtype=bool)
        else:
            near_det = (abs_det >= (_DET_THRESH - det_margin)) & (
                abs_det <= (_DET_THRESH + det_margin)
            )
            near_det |= ~np.isfinite(abs_det)

    if near_det.any():
        nd = np.flatnonzero(near_det)
        det_ref = np.linalg.det(rays[ids[nd]])
        keep1[nd] = np.abs(det_ref) > _DET_THRESH

    if not keep1.any():
        return _empty_result()

    det_zero = keep1 & (det == 0.0)
    np.copyto(det, 1.0, where=(~keep1) | det_zero)

    with np.errstate(over="ignore", invalid="ignore", divide="ignore"):
        inv_det = np.divide(1.0, det, out=det)

        d0 = d64[i0]
        w1 = d64[i1]
        w1 -= d0
        w2 = d64[i2]
        w2 -= d0

        # Closed-form 2x2 solution:
        #   n0 = (w1 * v2 - w2 * v1) / det
        #   n1 = (u1 * w2 - u2 * w1) / det
        #   n2 = d0 - a0 * n0 - b0 * n1
        n0 = w1 * v2
        np.multiply(w2, v1, out=v1)
        n0 -= v1
        n0 *= inv_det

        n1 = u1 * w2
        np.multiply(u2, w1, out=w1)
        n1 -= w1
        n1 *= inv_det

        np.multiply(a0, n0, out=a0)
        np.multiply(b0, n1, out=b0)
        n2 = d0
        n2 -= a0
        n2 -= b0

        # size = sqrt(n0^2 + n1^2 + n2^2), reusing u1/v2/u2 buffers
        size = np.multiply(n0, n0, out=u1)
        np.multiply(n1, n1, out=v2)
        size += v2
        np.multiply(n2, n2, out=u2)
        size += u2
        np.sqrt(size, out=size)

        # Conservative linear-in-(1/|det|) componentwise error bound vs dgesv
        r3 = r2 * r_max
        eb = np.multiply(size, 128.0 * _EPS64 * r3, out=w2)
        eb += 128.0 * _EPS64 * d_max * r2
        inv_ad = np.abs(inv_det, out=v1)
        eb *= inv_ad
        np.multiply(size, 64.0 * _EPS64 * r_max, out=a0)
        eb += a0
        eb += 64.0 * _EPS64 * d_max

        lo_size = fb_f / 4500.0
        hi_size = fb_f / 60.0
        lo_minus = lo_size * (1.0 - 8.0 * _EPS64)
        lo_plus = lo_size * (1.0 + 8.0 * _EPS64)
        hi_minus = hi_size * (1.0 - 8.0 * _EPS64)
        hi_plus = hi_size * (1.0 + 8.0 * _EPS64)

        s45 = np.multiply(size, 0.45, out=b0)
        m45 = np.multiply(eb, 2.40, out=v2)
        abs_n0 = np.abs(n0, out=u2)
        msz = np.multiply(eb, 3.05, out=w1)
        s04 = 0.04 * size
        m04 = 1.15 * eb

        bad_num = det_zero | (~np.isfinite(eb)) | (~np.isfinite(size))
        maybe = (
            keep1
            & (
                bad_num
                | (
                    (n1 >= (s45 - m45))
                    & (abs_n0 <= (s45 + m45))
                    & (n2 >= (s04 - m04))
                    & (size >= (lo_minus - msz))
                    & (size <= (hi_plus + msz))
                )
            )
        )

    m_idx = np.flatnonzero(maybe)
    m_cnt = int(len(m_idx))
    if m_cnt == 0:
        return _empty_result()

    n0_m = n0[m_idx]
    n1_m = n1[m_idx]
    n2_m = n2[m_idx]
    eb_m = eb[m_idx]
    sz_m = size[m_idx]
    s45_m = s45[m_idx]
    m45_m = m45[m_idx]
    msz_m = msz[m_idx]

    with np.errstate(over="ignore", invalid="ignore"):
        need_fb = (
            bad_num[m_idx]
            | (n1_m <= (s45_m + m45_m))
            | (abs_n0[m_idx] >= (s45_m - m45_m))
            | (n2_m <= (s04[m_idx] + m04[m_idx]))
            | (sz_m <= (lo_plus + msz_m))
            | (sz_m >= (hi_minus - msz_m))
        )

        # Fallback whenever [n_k - eb, n_k + eb] crosses a float32 rounding boundary.
        t64 = np.subtract(n0_m, eb_m)
        lo32 = t64.astype(np.float32)
        np.add(n0_m, eb_m, out=t64)
        need_fb |= lo32 != t64.astype(np.float32)

        np.subtract(n1_m, eb_m, out=t64)
        lo32 = t64.astype(np.float32)
        np.add(n1_m, eb_m, out=t64)
        need_fb |= lo32 != t64.astype(np.float32)

        np.subtract(n2_m, eb_m, out=t64)
        lo32 = t64.astype(np.float32)
        np.add(n2_m, eb_m, out=t64)
        need_fb |= lo32 != t64.astype(np.float32)

    planes = np.empty((m_cnt, 3), dtype=np.float64)
    planes[:, 0] = n0_m
    planes[:, 1] = n1_m
    planes[:, 2] = n2_m

    fb_pos = np.flatnonzero(need_fb)
    if len(fb_pos):
        fb_raw = m_idx[fb_pos]
        fb_ids = ids[fb_raw]
        sol = np.linalg.solve(rays[fb_ids], d64[fb_ids, None])[:, :, 0]
        sz = np.linalg.norm(sol, axis=1)
        ok = (
            (sol[:, 1] > 0.45 * sz)
            & (sol[:, 2] > 0.04 * sz)
            & (np.abs(sol[:, 0]) < 0.45 * sz)
            & (sz > lo_size)
            & (sz < hi_size)
        )
        planes[fb_pos] = sol
        if not ok.all():
            keep_m = np.ones(m_cnt, dtype=bool)
            keep_m[fb_pos] = ok
            return (
                np.ascontiguousarray(m_idx[keep_m], dtype=np.intp),
                np.ascontiguousarray(planes[keep_m], dtype=np.float64),
            )

    return np.ascontiguousarray(m_idx, dtype=np.intp), planes
