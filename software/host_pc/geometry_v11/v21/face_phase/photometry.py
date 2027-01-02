"""Pure-NumPy local plane-warped photometric matching, periodicity checks, and subpixel refinement."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .geometry import FacePlane, StereoCamera, horizontal_face_bounds_at_patch, project_stereo
from .types import FacePhaseConfig


@dataclass(frozen=True)
class PatchResult:
    ok: bool
    reason: str
    delta_d_px: float = 0.0
    sigma_px: float = 0.0
    zncc: float = 0.0
    gain: float = 1.0
    bias: float = 0.0


def smooth_roi_3x3(img_u8: np.ndarray, x0: int, x1: int, y0: int, y1: int) -> np.ndarray:
    """Separable [1, 2, 1]/4 binomial smoothing on a padded uint8 ROI -> float64 (y1-y0, x1-x0)."""
    h, w = img_u8.shape
    px0 = max(0, x0 - 1)
    px1 = min(w, x1 + 1)
    py0 = max(0, y0 - 1)
    py1 = min(h, y1 + 1)
    crop = img_u8[py0:py1, px0:px1].astype(np.float64)
    # Replicate border if ROI touched image boundary
    if y0 - 1 < 0:
        crop = np.vstack([crop[0:1, :], crop])
    if y1 + 1 > h:
        crop = np.vstack([crop, crop[-1:, :]])
    if x0 - 1 < 0:
        crop = np.hstack([crop[:, 0:1], crop])
    if x1 + 1 > w:
        crop = np.hstack([crop, crop[:, -1:]])
    # Separable 3x3 binomial filter
    tmp = 0.25 * crop[:-2, :] + 0.50 * crop[1:-1, :] + 0.25 * crop[2:, :]
    out = 0.25 * tmp[:, :-2] + 0.50 * tmp[:, 1:-1] + 0.25 * tmp[:, 2:]
    return out


def sample_rows_catmull_rom(
    img_u8: np.ndarray,
    rows_int: np.ndarray,
    u_coords: np.ndarray,
    *,
    need_deriv: bool = False,
) -> tuple[np.ndarray, np.ndarray | None]:
    """Exact 1D horizontal float64 Catmull-Rom cubic interpolation on integer rows.

    Args:
      img_u8: (H, W) uint8 rectified right image
      rows_int: (P, 1) or (P, P) int32 integer row indices
      u_coords: (P, P) float64 continuous horizontal coordinates (must be in [1, W-3])
      need_deriv: if True, also return analytical dI/du
    """
    k = np.floor(u_coords).astype(np.int32)
    t = u_coords - k
    t2 = t * t
    t3 = t2 * t

    p_m1 = img_u8[rows_int, k - 1].astype(np.float64)
    p_0 = img_u8[rows_int, k].astype(np.float64)
    p_1 = img_u8[rows_int, k + 1].astype(np.float64)
    p_2 = img_u8[rows_int, k + 2].astype(np.float64)

    val = 0.5 * (
        (-t + 2.0 * t2 - t3) * p_m1
        + (2.0 - 5.0 * t2 + 3.0 * t3) * p_0
        + (t + 4.0 * t2 - 3.0 * t3) * p_1
        + (-t2 + t3) * p_2
    )
    if not need_deriv:
        return val, None

    deriv = 0.5 * (
        (-1.0 + 4.0 * t - 3.0 * t2) * p_m1
        + (-10.0 * t + 9.0 * t2) * p_0
        + (1.0 + 8.0 * t - 9.0 * t2) * p_1
        + (-2.0 * t + 3.0 * t2) * p_2
    )
    return val, deriv


def _make_patch_weights(r_p: int) -> np.ndarray:
    """Gentle center-weighted window reducing boundary sensitivity while keeping high Fisher info."""
    grid = np.linspace(-1.0, 1.0, 2 * r_p + 1, dtype=np.float64)
    w1 = 0.65 + 0.35 * np.cos(0.5 * math.pi * grid)
    w2 = w1[:, None] * w1[None, :]
    return w2 / float(w2.sum())


def _weighted_zncc(a: np.ndarray, b: np.ndarray, w: np.ndarray) -> float:
    ma = float(np.sum(w * a))
    mb = float(np.sum(w * b))
    da = a - ma
    db = b - mb
    va = float(np.sum(w * da * da))
    vb = float(np.sum(w * db * db))
    denom = math.sqrt(va * vb)
    if denom <= 1e-12:
        return 0.0
    return float(np.sum(w * da * db) / denom)


def _check_left_periodicity(
    left_u8: np.ndarray,
    u_c: int,
    v_c: int,
    r_p: int,
    face: FacePlane,
    cam: StereoCamera,
    cfg: FacePhaseConfig,
) -> bool:
    """Return True if the left patch exhibits strong local horizontal self-similarity."""
    if face.hp_left_raw is None:
        return False
    _, w = left_u8.shape
    min_lag, max_lag = horizontal_face_bounds_at_patch(face.hp_left_raw, float(u_c), float(v_c), r_p, w)
    lag_cap = int(round(cfg.auto_max_lag_px * (0.5 + 0.5 * max(1.0, float(cam.width) / 640.0))))
    lo = max(-lag_cap, min_lag)
    hi = min(lag_cap, max_lag)

    y0 = v_c - r_p
    y1 = v_c + r_p + 1
    x0 = u_c - r_p
    x1 = u_c + r_p + 1
    p_sz = 2 * r_p + 1

    ref = left_u8[y0:y1, x0:x1].astype(np.float64).ravel()
    ref0 = ref - float(ref.mean())
    ref_norm = float(np.linalg.norm(ref0))
    if ref_norm <= 1e-9:
        return False
    ref_u = ref0 / ref_norm

    # Extract full horizontal strip once and vectorize all integer lags via sliding_window_view
    s_x0 = x0 + lo
    s_x1 = x1 + hi
    strip = left_u8[y0:y1, s_x0:s_x1].astype(np.float64)
    # Windows shape: (n_lags, p_sz, p_sz) where index i corresponds to lag = lo + i
    win = np.lib.stride_tricks.sliding_window_view(strip, p_sz, axis=1)
    # win shape is (p_sz, n_lags, p_sz) -> transpose to (n_lags, p_sz * p_sz)
    n_lags = win.shape[1]
    mat = np.moveaxis(win, 1, 0).reshape(n_lags, p_sz * p_sz)
    mat_c = mat - mat.mean(axis=1, keepdims=True)
    norms = np.linalg.norm(mat_c, axis=1)
    corr_all = np.where(norms > 1e-9, (mat_c @ ref_u) / np.maximum(1e-9, norms), 0.0)
    zero_idx = -lo

    for direction in (1, -1):
        max_steps = hi if direction > 0 else -lo
        if max_steps < 2:
            continue
        if direction > 0:
            corr = corr_all[zero_idx + 1 : zero_idx + 1 + max_steps]
        else:
            corr = corr_all[zero_idx - 1 :: -1][:max_steps]

        seen_valley = False
        min_so_far = 1.0
        for c_val in corr.tolist():
            if c_val < min_so_far:
                min_so_far = c_val
                if 1.0 - min_so_far >= cfg.auto_valley_drop:
                    seen_valley = True
            elif seen_valley and c_val >= cfg.auto_rebound_max:
                return True

        # Vectorized causal check for short half-integer periods (T = 2.5, 3.5, 4.5, 5.5 px),
        # interleaving [1.0, 1.5, 2.0, 2.5, ...] in strictly increasing lag order so a main-lobe
        # point at 1.5 px can never be treated as a rebound after a valley at 2.0 px.
        if max_steps >= 3:
            half_lags = np.array([1.5, 2.5, 3.5, 4.5, 5.5], dtype=np.float64) * direction
            keep = np.abs(half_lags) <= float(max_steps) - 0.5
            half_lags = half_lags[keep]
            if half_lags.size > 0:
                rows = np.arange(y0, y1, dtype=np.int32)[None, :, None]
                cols_base = np.arange(x0, x1, dtype=np.float64)[None, None, :]
                u_s = cols_base + half_lags[:, None, None]
                if float(u_s.min()) >= 1.0 and float(u_s.max()) <= float(w - 3):
                    p_sub, _ = sample_rows_catmull_rom(left_u8, rows, u_s, need_deriv=False)
                    pm = p_sub.reshape(half_lags.size, -1)
                    pm_c = pm - pm.mean(axis=1, keepdims=True)
                    pn = np.linalg.norm(pm_c, axis=1)
                    ch = np.where(pn > 1e-9, (pm_c @ ref_u) / np.maximum(1e-9, pn), 0.0)
                    # Interleave corr[0], ch[0], corr[1], ch[1], ..., corr[k]
                    interleaved: list[float] = []
                    for j in range(ch.size):
                        interleaved.append(float(corr[j]))
                        interleaved.append(float(ch[j]))
                    if ch.size < corr.size:
                        interleaved.append(float(corr[ch.size]))
                    seen_v = False
                    min_v = 1.0
                    for c_val in interleaved:
                        if c_val < min_v:
                            min_v = c_val
                            if 1.0 - min_v >= cfg.auto_valley_drop:
                                seen_v = True
                        elif seen_v and c_val >= cfg.auto_rebound_max:
                            return True

    return False


def check_face_2d_periodicity(
    left_u8: np.ndarray,
    face: FacePlane,
    cam: StereoCamera,
    cfg: FacePhaseConfig,
) -> bool:
    """Check perspective-unwarped face interior for global 2D periodic/repetitive patterns.

    Unwarping into face-local (s, t) coordinates makes periodicity detection invariant to
    3D slant, yaw, pitch, roll, and image resolution (catching tilted checkerboards and
    diagonal stripes that shear out of purely horizontal 1D correlation).
    """
    n = int(cfg.face_2d_auto_grid)
    p0 = face.quad_3d[0]
    e1 = face.quad_3d[1] - p0
    e2 = face.quad_3d[3] - p0

    grid = np.linspace(0.08, 0.92, n, dtype=np.float64)
    ss, tt = np.meshgrid(grid, grid, indexing="xy")
    pts = p0[None, None, :] + ss[:, :, None] * e1[None, None, :] + tt[:, :, None] * e2[None, None, :]
    uv, _ = project_stereo(pts, cam)
    u = uv[:, :, 0]
    v = uv[:, :, 1]

    # Require the unwarped face interior to stay inside the left image
    if (
        float(u.min()) < 0.0
        or float(u.max()) > float(cam.width - 2)
        or float(v.min()) < 0.0
        or float(v.max()) > float(cam.height - 2)
    ):
        return False

    u0 = np.floor(u).astype(np.int32)
    v0 = np.floor(v).astype(np.int32)
    du = u - u0
    dv = v - v0
    img = (
        (1.0 - du) * (1.0 - dv) * left_u8[v0, u0].astype(np.float64)
        + du * (1.0 - dv) * left_u8[v0, u0 + 1].astype(np.float64)
        + (1.0 - du) * dv * left_u8[v0 + 1, u0].astype(np.float64)
        + du * dv * left_u8[v0 + 1, u0 + 1].astype(np.float64)
    )

    # Ignore nearly flat faces (handled by low_texture gate)
    if float(np.std(img)) < cfg.min_smooth_std:
        return False

    img = img - float(img.mean())
    m = 2 * n
    f_img = np.fft.rfft2(img, s=(m, m))
    ac = np.fft.irfft2(f_img * np.conj(f_img), s=(m, m))

    ones = np.ones((n, n), dtype=np.float64)
    f_one = np.fft.rfft2(ones, s=(m, m))
    cnt = np.fft.irfft2(f_one * np.conj(f_one), s=(m, m))

    f_img2 = np.fft.rfft2(img * img, s=(m, m))
    e_a = np.fft.irfft2(f_img2 * np.conj(f_one), s=(m, m))
    e_b = np.fft.irfft2(f_one * np.conj(f_img2), s=(m, m))
    s_a = np.fft.irfft2(f_img * np.conj(f_one), s=(m, m))
    s_b = np.fft.irfft2(f_one * np.conj(f_img), s=(m, m))

    cnt_safe = np.maximum(1.0, cnt)
    num = ac - (s_a * s_b) / cnt_safe
    va = np.maximum(1e-9, e_a - (s_a * s_a) / cnt_safe)
    vb = np.maximum(1e-9, e_b - (s_b * s_b) / cnt_safe)
    zncc2d = np.fft.fftshift(num / np.sqrt(va * vb))

    c = m // 2
    lim = int(0.48 * n)
    sub = zncc2d[c - lim : c + lim + 1, c - lim : c + lim + 1]
    side = 2 * lim + 1

    # Pure-NumPy BFS to mask out the central autocorrelation lobe (> 0.42)
    above = sub > 0.42
    visited = np.zeros((side, side), dtype=bool)
    stack = [(lim, lim)]
    visited[lim, lim] = True
    while stack:
        cy, cx = stack.pop()
        for ny, nx in ((cy - 1, cx), (cy + 1, cx), (cy, cx - 1), (cy, cx + 1)):
            if 0 <= ny < side and 0 <= nx < side and not visited[ny, nx] and above[ny, nx]:
                visited[ny, nx] = True
                stack.append((ny, nx))

    yy, xx = np.mgrid[-lim : lim + 1, -lim : lim + 1]
    outside = (~visited) & ((xx * xx + yy * yy) >= 9)
    if not np.any(outside):
        return False
    return float(sub[outside].max()) >= cfg.face_2d_auto_max


def match_patch(
    left_u8: np.ndarray,
    right_u8: np.ndarray,
    left_smooth: np.ndarray,
    roi_x0: int,
    roi_y0: int,
    u_c: int,
    v_c: int,
    r_p: int,
    weights: np.ndarray,
    face: FacePlane,
    cam: StereoCamera,
    cfg: FacePhaseConfig,
) -> PatchResult:
    """Estimate plane-warped subpixel disparity residual delta_d = d_obs - d_model for one patch."""
    y0 = v_c - r_p
    y1 = v_c + r_p + 1
    x0 = u_c - r_p
    x1 = u_c + r_p + 1

    patch_l_u8 = left_u8[y0:y1, x0:x1]
    # 1. Saturation check on left patch
    sat_l = float(np.mean((patch_l_u8 <= 1) | (patch_l_u8 >= 254)))
    if sat_l > cfg.max_sat_fraction:
        return PatchResult(ok=False, reason="saturated")

    # 2. Smoothed texture & horizontal epipolar gradient check (rejects flat / noisy constant / horizontal stripes)
    sy0 = y0 - roi_y0
    sy1 = y1 - roi_y0
    sx0 = x0 - roi_x0
    sx1 = x1 - roi_x0
    sm = left_smooth[sy0:sy1, sx0:sx1]
    sm_std = float(np.std(sm))
    if sm_std < cfg.min_smooth_std:
        return PatchResult(ok=False, reason="low_texture")

    # Central horizontal gradient on smoothed ROI (exact interior of ROI)
    gx_sm = 0.5 * (
        left_smooth[sy0:sy1, sx0 + 1 : sx1 + 1] - left_smooth[sy0:sy1, sx0 - 1 : sx1 - 1]
    )
    gx_rms = math.sqrt(float(np.mean(gx_sm * gx_sm)))
    if gx_rms < cfg.min_smooth_gx_rms:
        return PatchResult(ok=False, reason="low_texture")

    # 3. Conditioning against pure linear / exponential ramps in left patch itself
    # Check orthogonality of gx_sm to span(1, sm)
    sm_vec = sm.ravel()
    gx_vec = gx_sm.ravel()
    w_vec = weights.ravel()
    m_sm = float(np.sum(w_vec * sm_vec))
    sm_c = sm_vec - m_sm
    m_gx = float(np.sum(w_vec * gx_vec))
    gx_c = gx_vec - m_gx
    var_sm = float(np.sum(w_vec * sm_c * sm_c))
    if var_sm > 1e-12:
        proj_coef = float(np.sum(w_vec * gx_c * sm_c)) / var_sm
        gx_perp = gx_c - proj_coef * sm_c
    else:
        gx_perp = gx_c
    norm_gx = math.sqrt(float(np.sum(w_vec * gx_vec * gx_vec)))
    norm_perp = math.sqrt(float(np.sum(w_vec * gx_perp * gx_perp)))
    if norm_gx <= 1e-9 or (norm_perp / norm_gx) < cfg.min_ortho_ratio:
        return PatchResult(ok=False, reason="low_texture")

    # 4. Left-image horizontal periodicity / repetitive-pattern check
    if _check_left_periodicity(left_u8, u_c, v_c, r_p, face, cam, cfg):
        return PatchResult(ok=False, reason="repetitive")

    # 5. Plane-warped right-eye base coordinates for every pixel in this patch:
    #    u_R0(u, v) = u - d_model(u, v) = (1 - a_u)*u - a_v*v - a_0
    u_grid = np.arange(x0, x1, dtype=np.float64)[None, :]
    v_grid = np.arange(y0, y1, dtype=np.float64)[:, None]
    u_r0 = (1.0 - face.a_u) * u_grid - face.a_v * v_grid - face.a_0
    rows_int = np.arange(y0, y1, dtype=np.int32)[:, None]

    patch_l = patch_l_u8.astype(np.float64)

    # 6. Coarse 1D ZNCC scan across extended range [-scan_radius, +scan_radius] (clipped to image bounds)
    #    Scanning wider than max_delta_px catches both large deviations and multi-peak ambiguity!
    u_r0_min = float(u_r0.min())
    u_r0_max = float(u_r0.max())
    # u_R = u_r0 - delta must stay in [1.0, W - 3.0] for Catmull-Rom 4-tap stencil
    delta_min_img = u_r0_max - float(cam.width - 3)
    delta_max_img = u_r0_min - 1.0
    scan_lo = max(-cfg.scan_radius_px, delta_min_img)
    scan_hi = min(cfg.scan_radius_px, delta_max_img)
    if scan_lo > cfg.max_delta_px or scan_hi < -cfg.max_delta_px or scan_hi < scan_lo:
        return PatchResult(ok=False, reason="low_zncc")

    n_steps = int(math.floor((scan_hi - scan_lo) / cfg.scan_step_px)) + 1
    deltas = np.linspace(scan_lo, scan_hi, max(3, n_steps))
    # Vectorized coarse Catmull-Rom sampling + weighted ZNCC over all scan lags at once
    u_all = u_r0[None, :, :] - deltas[:, None, None]
    r_all, _ = sample_rows_catmull_rom(right_u8, rows_int[None, :, :], u_all, need_deriv=False)
    r_flat_all = r_all.reshape(deltas.size, -1)
    l_flat = patch_l.ravel()
    ml = float(np.dot(w_vec, l_flat))
    dl = l_flat - ml
    vl = float(np.dot(w_vec, dl * dl))
    if vl <= 1e-12:
        return PatchResult(ok=False, reason="low_texture")
    mr_all = r_flat_all @ w_vec
    dr_all = r_flat_all - mr_all[:, None]
    vr_all = (dr_all * dr_all) @ w_vec
    denom_all = np.sqrt(np.maximum(0.0, vl * vr_all))
    w_dl = w_vec * dl
    scores = np.where(denom_all > 1e-12, (dr_all @ w_dl) / np.maximum(1e-12, denom_all), 0.0)

    best_idx = int(np.argmax(scores))
    best_score = float(scores[best_idx])
    best_delta = float(deltas[best_idx])

    if best_score < cfg.min_zncc - 0.12:
        return PatchResult(ok=False, reason="low_zncc")

    # Check if the global best match lies outside the trusted residual range -> large deviation!
    if abs(best_delta) > cfg.max_delta_px + 0.5 * cfg.scan_step_px:
        return PatchResult(ok=False, reason="large_deviation")

    # Check for competing secondary peak in the cross-correlation profile (repetitive / ambiguous).
    # Must drop into a genuine valley and then REBOUND to a competing peak (avoiding monotonic
    # shoulders of wide smooth non-repetitive features, especially at 720p+).
    for direction in (-1, 1):
        idx = best_idx + direction
        min_valley = best_score
        past_lobe = False
        while 0 <= idx < deltas.size:
            sc = float(scores[idx])
            sep = abs(float(deltas[idx]) - best_delta)
            if sc < min_valley:
                min_valley = sc
                if best_score - min_valley >= 0.14:
                    past_lobe = True
            elif (
                past_lobe
                and sep >= cfg.cross_second_min_sep_px
                and (sc - min_valley) >= 0.08
                and sc >= best_score - cfg.cross_second_margin
                and sc >= best_score * cfg.cross_second_ratio
            ):
                return PatchResult(ok=False, reason="ambiguous_peak")
            idx += direction

    # 7. Subpixel affine-photometric Gauss-Newton refinement:
    #    minimize sum_i w_i * (alpha * R_i(delta) + beta - L_i)^2
    delta = best_delta
    l_flat = patch_l.ravel()
    n_pix = l_flat.size
    alpha = 1.0
    beta = 0.0
    converged = False
    r_flat = np.empty_like(l_flat)
    dr_flat = np.empty_like(l_flat)

    for it in range(cfg.gn_max_iters):
        u_cur = u_r0 - delta
        if float(u_cur.min()) < 1.0 or float(u_cur.max()) > float(cam.width - 3):
            return PatchResult(ok=False, reason="large_deviation")

        r_cur, dr_cur = sample_rows_catmull_rom(right_u8, rows_int, u_cur, need_deriv=True)
        r_flat = r_cur.ravel()
        dr_flat = dr_cur.ravel()

        # Closed-form optimal (alpha, beta) at current delta on iteration 0
        if it == 0:
            mr = float(np.sum(w_vec * r_flat))
            ml = float(np.sum(w_vec * l_flat))
            rc = r_flat - mr
            lc = l_flat - ml
            vr = float(np.sum(w_vec * rc * rc))
            if vr <= 1e-10:
                return PatchResult(ok=False, reason="low_zncc")
            alpha = float(np.sum(w_vec * rc * lc) / vr)
            beta = ml - alpha * mr
            if not (cfg.min_gain <= alpha <= cfg.max_gain):
                return PatchResult(ok=False, reason="bad_gain")

        # Residual and 3-column Jacobian J = [-alpha * dR/du, R, 1]
        resid = alpha * r_flat + beta - l_flat
        j0 = -alpha * dr_flat
        j1 = r_flat

        # Weighted normal matrix H = J^T W J (3x3) and g = J^T W r
        wj0 = w_vec * j0
        wj1 = w_vec * j1
        h00 = float(np.dot(wj0, j0))
        h01 = float(np.dot(wj0, j1))
        h02 = float(np.sum(wj0))
        h11 = float(np.dot(wj1, j1))
        h12 = float(np.sum(wj1))
        h22 = 1.0  # sum(w_vec) == 1.0

        H = np.array(
            [[h00, h01, h02], [h01, h11, h12], [h02, h12, h22]],
            dtype=np.float64,
        )
        g = np.array(
            [float(np.dot(wj0, resid)), float(np.dot(wj1, resid)), float(np.sum(w_vec * resid))],
            dtype=np.float64,
        )

        # Tiny damping for numerical stability
        H_reg = H + np.diag([1e-8 * max(1.0, h00), 1e-8 * max(1.0, h11), 1e-10])
        try:
            step = -np.linalg.solve(H_reg, g)
        except np.linalg.LinAlgError:
            return PatchResult(ok=False, reason="diverged")

        d_step = float(np.clip(step[0], -cfg.gn_max_step_px, cfg.gn_max_step_px))
        delta += d_step
        alpha += float(step[1])
        beta += float(step[2])

        if abs(delta - best_delta) > cfg.gn_max_drift_from_coarse_px:
            return PatchResult(ok=False, reason="diverged")
        if abs(d_step) < cfg.gn_tol_px:
            converged = True
            break

    if not converged and abs(delta - best_delta) > 0.5:
        return PatchResult(ok=False, reason="diverged")
    if abs(delta) > cfg.max_delta_px:
        return PatchResult(ok=False, reason="large_deviation")

    # Final evaluation at converged delta
    u_fin = u_r0 - delta
    if float(u_fin.min()) < 1.0 or float(u_fin.max()) > float(cam.width - 3):
        return PatchResult(ok=False, reason="large_deviation")
    r_fin, dr_fin = sample_rows_catmull_rom(right_u8, rows_int, u_fin, need_deriv=True)

    # Check saturation on matched right patch
    sat_r = float(np.mean((r_fin <= 1.0) | (r_fin >= 254.0)))
    if sat_r > cfg.max_sat_fraction:
        return PatchResult(ok=False, reason="saturated")

    zncc_fin = _weighted_zncc(patch_l, r_fin, weights)
    if zncc_fin < cfg.min_zncc:
        return PatchResult(ok=False, reason="low_zncc")

    # Re-solve exact final (alpha, beta) and Cramér-Rao uncertainty from Schur complement of H
    r_flat = r_fin.ravel()
    dr_flat = dr_fin.ravel()
    mr = float(np.sum(w_vec * r_flat))
    ml = float(np.sum(w_vec * l_flat))
    rc = r_flat - mr
    lc = l_flat - ml
    vr = float(np.sum(w_vec * rc * rc))
    if vr <= 1e-10:
        return PatchResult(ok=False, reason="low_zncc")
    alpha = float(np.sum(w_vec * rc * lc) / vr)
    beta = ml - alpha * mr
    if not (cfg.min_gain <= alpha <= cfg.max_gain):
        return PatchResult(ok=False, reason="bad_gain")

    resid = alpha * r_flat + beta - l_flat
    j0 = -alpha * dr_flat
    j1 = r_flat
    wj0 = w_vec * j0
    wj1 = w_vec * j1
    H = np.array(
        [
            [float(np.dot(wj0, j0)), float(np.dot(wj0, j1)), float(np.sum(wj0))],
            [float(np.dot(wj0, j1)), float(np.dot(wj1, j1)), float(np.sum(wj1))],
            [float(np.sum(wj0)), float(np.sum(wj1)), 1.0],
        ],
        dtype=np.float64,
    )
    # Effective independent pixels in weighted patch: n_eff = 1 / sum(w^2) / corr_factor
    n_eff_w = 1.0 / max(1e-12, float(np.sum(w_vec * w_vec)))
    # Account for PSF/interpolation correlation (~2.25 px^2) so sigma_px is honest
    n_indep = max(4.0, n_eff_w / 2.25)
    # Weighted residual variance (since sum(w)=1, mse = sum(w * resid^2))
    mse = float(np.sum(w_vec * resid * resid))
    # Note: H is normalized by sum(w)=1, so Fisher matrix is n_indep * H
    try:
        H_inv = np.linalg.inv(H)
        h_inv_00 = float(H_inv[0, 0])
    except np.linalg.LinAlgError:
        return PatchResult(ok=False, reason="low_conditioning")

    if not math.isfinite(h_inv_00) or h_inv_00 <= 0.0:
        return PatchResult(ok=False, reason="low_conditioning")

    # Floor residual noise at 0.75 gray levels to avoid overconfidence on noiseless synthetic patches
    s2 = max(mse, 0.75 * 0.75) * (n_indep / max(1.0, n_indep - 3.0))
    sigma_px = math.sqrt(s2 * h_inv_00 / n_indep)
    if not math.isfinite(sigma_px) or sigma_px > cfg.max_patch_sigma_px:
        return PatchResult(ok=False, reason="low_conditioning")

    return PatchResult(
        ok=True,
        reason="ok",
        delta_d_px=float(delta),
        sigma_px=float(sigma_px),
        zncc=float(zncc_fin),
        gain=float(alpha),
        bias=float(beta),
    )
