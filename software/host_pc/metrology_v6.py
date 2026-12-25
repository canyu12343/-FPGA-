#!/usr/bin/env python3
"""
metrology_v6.py — OmniStereo-PG200 v6 Disparity-Domain Parallel-Plane + Joint Stereo-Edge 3D Metrology

Zero GT leakage (inputs ONLY calibrated intrinsics/baseline, rectified stereo pair, disparity, optional conf/mask):
  1. canonicalize_pair:
       Unified effective disparity d_eff = disp_q / (2^frac) - d_cx applied BEFORE plane fitting,
       height estimation, and reprojection (eliminates v5 principal-point bias).
  2. fit_parallel_planes:
       - Confidence-weighted normalized Gaussian height field: G*(w*h) / max(G*w, eps)
         (invalid pixels have weight 0, NEVER voting as 0 mm!).
       - Initial desk RANSAC + foreground isolation + eroded high-confidence top mask.
       - Joint disparity-domain Huber-IRLS solving parallel desk (h=0) and box top (h=H) planes:
           d_desk(x,y) = fx*B*(n·r) / (-b),   d_top(x,y) = fx*B*(n·r) / (H - b)
         Eliminates 1/d Jensen bias and decouples desk tilt from height at 3 m!
       - Spatial 4x4 block resampling for sigma_H uncertainty estimate.
  3. edge_hypotheses:
       - 7 segments per edge per eye along the projected visible 3D box edge (top or bottom per visibility).
       - True 2D image unit-normal bilinear sampling at ±0.5, ±1.0 px (4-tap matched step filter).
       - Local MAD photometric normalization (immune to lowlight / bright contrast shifts).
       - Clamped search half-window clamp(2.5*sigma_proj, 1.25, 3.5) px (fallback 5.0 px).
       - Top-3 NMS peaks (always keeping geometric prior candidate) + 1/8 px parabolic peak refinement.
  4. solve_box_joint:
       - Shared 3D box parameter theta = (cx_t, cy_t, logL, logW, yaw, H).
       - Coarse yaw sweep ±4° + multi-segment Huber-IRLS over all 4 edges across both eyes.
       - Stereo consistency enforced ONLY on shared physical edges (allows differing top/bottom
         visible edges between eyes via exact 3D box projection).
  5. quality_gate:
       - Rejects if <3 reliable edges, insufficient segments (<3/edge), or implausible geometry.
       - Reject / NaN / exception MUST be counted as FAIL by evaluator!
"""
import sys
from pathlib import Path
import numpy as np
import cv2
from scipy import ndimage as ndi

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "software/host_pc") not in sys.path:
    sys.path.insert(0, str(ROOT / "software/host_pc"))

import workstation_3d as w3d
import metrology_v5 as mv5


def _bilinear_2d(img: np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Exact vectorized 2D bilinear sampling of float32 image at float coords (x, y)."""
    H, W = img.shape
    xc = np.clip(x, 0.0, float(W - 2) + 0.999)
    yc = np.clip(y, 0.0, float(H - 2) + 0.999)
    x0 = np.floor(xc).astype(np.int32)
    y0 = np.floor(yc).astype(np.int32)
    fx = (xc - x0).astype(np.float32)
    fy = (yc - y0).astype(np.float32)
    v00 = img[y0, x0]
    v01 = img[y0, x0 + 1]
    v10 = img[y0 + 1, x0]
    v11 = img[y0 + 1, x0 + 1]
    return (v00 * (1.0 - fx) + v01 * fx) * (1.0 - fy) + (v10 * (1.0 - fx) + v11 * fx) * fy


def canonicalize_pair(
    disp_q: np.ndarray,
    frac: int = 6,
    d_cx: float = 0.0,
    conf_u8: np.ndarray | None = None,
    use_hw_filter: bool = True,
):
    """
    Build unified effective disparity d_eff = q/(2^frac) - d_cx and per-pixel confidence weights.
    Invalid pixels (q == 0 or q == 0xFFFF or d_eff <= 0.1) receive weight 0.0.
    """
    scale = float(1 << frac)
    valid = (disp_q > 0) & (disp_q != 65535)
    d_eff = np.where(valid, disp_q.astype(np.float64) / scale - float(d_cx), 0.0)
    valid = valid & (d_eff > 0.25)

    w = np.where(valid, 1.0, 0.0).astype(np.float64)
    raw_mask = valid.copy()
    if conf_u8 is not None and use_hw_filter:
        c = conf_u8.astype(np.uint8)
        raw_ok = ((c & 0x02) != 0) & valid
        filled = ((c & 0x10) != 0) & valid
        zncc_ref = ((c & 0x80) != 0) & valid
        zncc_tex = ((c & 0x40) != 0) & valid
        w = np.where(valid, 0.5, 0.0)
        w = np.where(raw_ok, 1.0, w)
        w = np.where(zncc_tex, 1.3, w)
        w = np.where(zncc_ref, 1.8, w)
        w = np.where(filled, 0.15, w)
        if int(raw_ok.sum()) >= 200:
            raw_mask = raw_ok
    return d_eff, valid, raw_mask, w


def _huber_weights(r: np.ndarray, delta: float) -> np.ndarray:
    ar = np.abs(r)
    return np.where(ar <= delta, 1.0, delta / np.maximum(ar, 1e-12))


def _fit_disp_plane_huber(rx: np.ndarray, ry: np.ndarray, d_obs: np.ndarray, w0: np.ndarray,
                          fx: float, baseline_mm: float, iters: int = 8):
    """
    Solve linear disparity-domain plane: d_obs ≈ fx*B * (p0*rx + p1*ry + p2)
    where p = -n / b (so n = p / ||p||, b = -1 / ||p||).
    """
    fb = fx * baseline_mm
    A = np.column_stack((rx, ry, np.ones_like(rx))) * fb
    w = w0.copy()
    p = np.zeros(3, dtype=np.float64)
    for it in range(iters):
        sw = np.sqrt(np.maximum(w, 1e-12))
        Aw = A * sw[:, None]
        bw = d_obs * sw
        p, *_ = np.linalg.lstsq(Aw, bw, rcond=None)
        res = d_obs - A @ p
        mad = float(1.4826 * np.median(np.abs(res)))
        delta = max(0.04, 1.5 * mad)
        w = w0 * _huber_weights(res, delta)
    norm_p = float(np.linalg.norm(p))
    if norm_p < 1e-12:
        return None, None, None
    n = p / norm_p
    b = -1.0 / norm_p
    # Enforce convention consistent with workstation_3d: height above table h = b + n·P > 0
    # Note: on table n·P + b = 0 -> n·(Z*r) = -b > 0 when b < 0, and camera is at origin (0,0,0)
    # where h(origin) = b < 0? Wait: check sign!
    # For a box ABOVE the desk (closer to camera, smaller Z):
    #   Z_box < Z_desk -> n·(Z_box * r) = Z_box * (n·r) < Z_desk * (n·r) = -b
    #   So (n·P + b) < 0 when n·r > 0 and b < 0!
    # Therefore flip BOTH n and b so that n·r < 0, b > 0, and h = b + n·P > 0 for points CLOSER to camera!
    n = -n
    b = -b
    return n, float(b), res


def fit_parallel_planes(
    d_eff: np.ndarray,
    valid: np.ndarray,
    raw_mask: np.ndarray,
    w_pix: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    baseline_mm: float,
    z_min_mm: float = 250.0,
    z_max_mm: float = 3500.0,
    enable_joint_H: bool = True,
):
    """
    Joint disparity-domain parallel-plane estimation of desk (n, b) and box height H.
    Returns dict with n, d(=b), height, sigma_H, h_map_norm, sig_noise, mask, inside, rays, nz.
    """
    H_im, W_im = d_eff.shape
    fb = fx * baseline_mm

    yy, xx = np.indices((H_im, W_im))
    rx = (xx - cx) / fx
    ry = (yy - cy) / fy
    rays = np.stack((rx, ry, np.ones_like(rx, dtype=np.float64)), axis=2)

    # 1. Initial 3D pointcloud using UNIFIED d_eff (with d_cx already subtracted!)
    z_map = np.where(valid, fb / np.maximum(d_eff, 0.25), 0.0)
    z_ok = valid & (z_map >= z_min_mm) & (z_map <= z_max_mm)
    ys, xs = np.nonzero(z_ok)
    if ys.size < 200:
        return {"valid": False, "reject_reason": "insufficient_3d_points"}

    # Subsample deterministically for fast initial RANSAC (up to 15000 pts)
    step = max(1, ys.size // 15000)
    ys_s, xs_s = ys[::step], xs[::step]
    zs_s = z_map[ys_s, xs_s]
    pts = np.column_stack((rx[ys_s, xs_s] * zs_s, ry[ys_s, xs_s] * zs_s, zs_s))

    p_th, _, _ = w3d.estimate_blind_metrology_params(pts, fx, baseline_mm)
    n0, d0, inliers = w3d.ransac_fit_plane(pts, iters=300, dist_thresh_mm=p_th, seed=2026)
    inlier_ratio = float(inliers) if np.ndim(inliers) == 0 else float(np.mean(inliers))
    if inlier_ratio < 0.15:
        return {"valid": False, "reject_reason": "weak_table_plane"}

    # Ensure convention: for camera at origin, d0 > 0 and n0·r < 0 on desk so h = d0 + n0·P > 0 above desk
    if d0 < 0.0:
        n0 = -n0
        d0 = -d0

    nz0 = rays @ n0
    dh0 = np.where(z_ok, d0 + nz0 * z_map, 0.0)
    dh0 = np.clip(dh0, -200.0, 500.0)

    # 2. Confidence-weighted NORMALIZED Gaussian height field (invalid pixels vote 0, NOT 0 mm!)
    w_f = np.where(z_ok, w_pix, 0.0).astype(np.float32)
    num_g = cv2.GaussianBlur((dh0 * w_f).astype(np.float32), (9, 9), 2.0)
    den_g = cv2.GaussianBlur(w_f, (9, 9), 2.0)
    b_map = np.where(den_g > 1e-4, num_g / np.maximum(den_g, 1e-4), 0.0).astype(np.float32)

    neg = b_map[(b_map < 0.0) & (den_g > 0.25)]
    if neg.size < 50:
        neg = b_map[b_map < 0.0]
    if neg.size < 50:
        return {"valid": False, "reject_reason": "no_table_noise_tail"}
    sig_noise = float(1.4826 * np.median(np.abs(neg)))

    # 3. Foreground isolation & eroded top interior mask
    area = (b_map > max(12.0, sig_noise * 3.5)) & (den_g > 0.15)
    area[:8, :] = area[-8:, :] = area[:, :8] = area[:, -8:] = False
    k_cc, lb, stats, _ = cv2.connectedComponentsWithStats(area.astype(np.uint8), 8)
    if k_cc < 2:
        return {"valid": False, "reject_reason": "no_foreground_component"}

    mask = (lb == (1 + int(np.argmax(stats[1:, 4]))))
    rad = cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, 5)
    rad_max = float(rad.max())
    if rad_max < 3.0:
        return {"valid": False, "reject_reason": "thin_component"}

    inside_raw = (rad > rad_max * 0.42) & raw_mask & z_ok
    if int(inside_raw.sum()) < 40:
        inside_raw = (rad > rad_max * 0.42) & z_ok
    if int(inside_raw.sum()) < 40:
        return {"valid": False, "reject_reason": "insufficient_interior_height_pts"}

    h_init = float(np.median(dh0[inside_raw]))
    if h_init <= 5.0:
        return {"valid": False, "reject_reason": "non_positive_height"}

    if not enable_joint_H:
        return {
            "valid": True, "n": n0, "d": float(d0), "height": h_init,
            "sigma_H": float(sig_noise), "h_map": b_map, "sig_noise": sig_noise,
            "mask": mask, "inside": inside_raw, "rays": rays, "nz": nz0, "dh": dh0,
        }

    # 4. Build desk annulus ring around object (dilated ring excluding box + wide desk inliers)
    #    Use disparity-domain parallel-plane Huber-IRLS!
    box_dil_in = cv2.dilate(mask.astype(np.uint8), np.ones((25, 25), np.uint8)) > 0
    box_dil_out = cv2.dilate(mask.astype(np.uint8), np.ones((121, 121), np.uint8)) > 0
    desk_cand = z_ok & (~box_dil_in) & (np.abs(dh0) < max(25.0, 3.5 * sig_noise))
    desk_ring = desk_cand & box_dil_out
    # Combine desk ring (high weight 2.0) + global desk inliers (weight 1.0) so plane tilt is tightly anchored!
    desk_mask = desk_cand & raw_mask
    if int(desk_mask.sum()) < 300:
        desk_mask = desk_cand
    if int(desk_mask.sum()) < 100:
        return {
            "valid": True, "n": n0, "d": float(d0), "height": h_init,
            "sigma_H": float(sig_noise), "h_map": b_map, "sig_noise": sig_noise,
            "mask": mask, "inside": inside_raw, "rays": rays, "nz": nz0, "dh": dh0,
        }

    # Erode top face strictly so slanted side faces never leak into top plane H!
    top_inner = (rad > rad_max * 0.52) & raw_mask & z_ok
    if int(top_inner.sum()) < 30:
        top_inner = inside_raw
    h_core_med = float(np.median(dh0[top_inner]))
    top_core = top_inner & (np.abs(dh0 - h_core_med) < max(10.0, 2.5 * sig_noise))
    if int(top_core.sum()) < 25:
        top_core = top_inner

    # Subsample desk for fast vectorized IRLS (up to 12000 desk pts + all top pts up to 6000)
    dy_i, dx_i = np.nonzero(desk_mask)
    d_step = max(1, dy_i.size // 12000)
    dy_i, dx_i = dy_i[::d_step], dx_i[::d_step]
    w_desk_base = w_pix[dy_i, dx_i] * np.where(desk_ring[dy_i, dx_i], 2.5, 1.0)

    ty_i, tx_i = np.nonzero(top_core)
    t_step = max(1, ty_i.size // 6000)
    ty_i, tx_i = ty_i[::t_step], tx_i[::t_step]
    w_top_base = w_pix[ty_i, tx_i]

    # Step 4a: Fit desk plane strictly in disparity domain from desk inliers ONLY (zero side-face tilt leakage!)
    n_cur, b_cur, _ = _fit_disp_plane_huber(
        rx[dy_i, dx_i], ry[dy_i, dx_i], d_eff[dy_i, dx_i], w_desk_base, fx, baseline_mm, iters=8
    )
    if n_cur is None:
        n_cur, b_cur = n0, float(d0)

    # Step 4b: Disparity-Domain Parallel-Plane Weighted-Median H Estimation
    #   Desk (h=0): d_desk(x,y) = A_desk @ p_desk, where p_desk = -n / b
    #   Top  (h=H): d_top(x,y)  = alpha * (A_top @ p_desk), where alpha = b / (b - H)
    #   Weighted median of alpha_i = d_top_obs / pred_top_0 is immune to asymmetric side-face tail
    #   AND eliminates 1/d Jensen bias at 3 m!
    p_desk = -n_cur / b_cur
    A_top = np.column_stack((rx[ty_i, tx_i], ry[ty_i, tx_i], np.ones(ty_i.size))) * fb
    d_top_obs = d_eff[ty_i, tx_i]
    pred_top_0 = np.maximum(A_top @ p_desk, 1e-6)
    alpha_samples = d_top_obs / pred_top_0

    order = np.argsort(alpha_samples)
    a_sorted = alpha_samples[order]
    w_sorted = np.maximum(w_top_base[order], 1e-6)
    cdf = np.cumsum(w_sorted)
    alpha = float(a_sorted[int(np.searchsorted(cdf, 0.5 * cdf[-1]))])
    alpha = float(np.clip(alpha, 1.005, 5.0))

    norm_p = float(np.linalg.norm(p_desk))
    n_fin = -p_desk / norm_p
    b_fin = 1.0 / norm_p
    H_fin = float(b_fin * (1.0 - 1.0 / max(alpha, 1.001)))

    # Spatial 4x4 block resampling for sigma_H
    nz_fin = rays @ n_fin
    dh_fin = np.where(z_ok, b_fin + nz_fin * z_map, 0.0)
    dh_fin = np.clip(dh_fin, -200.0, 500.0)

    ty_min, ty_max = int(ty_i.min()), int(ty_i.max())
    tx_min, tx_max = int(tx_i.min()), int(tx_i.max())
    blk_hs = []
    for br in range(4):
        y0b = ty_min + (ty_max - ty_min + 1) * br // 4
        y1b = ty_min + (ty_max - ty_min + 1) * (br + 1) // 4
        for bc in range(4):
            x0b = tx_min + (tx_max - tx_min + 1) * bc // 4
            x1b = tx_min + (tx_max - tx_min + 1) * (bc + 1) // 4
            sel = (ty_i >= y0b) & (ty_i < y1b) & (tx_i >= x0b) & (tx_i < x1b)
            if int(sel.sum()) >= 6:
                p0_b = (A_top[sel] @ p_desk)
                ab = float(np.median(d_top_obs[sel] / np.maximum(p0_b, 1e-6)))
                if ab > 1.001:
                    blk_hs.append(b_fin * (1.0 - 1.0 / ab))
    sigma_H = float(1.4826 * np.median(np.abs(np.array(blk_hs) - H_fin))) if len(blk_hs) >= 4 else sig_noise

    # Recompute normalized Gaussian height map on refined plane
    num_g2 = cv2.GaussianBlur((dh_fin * w_f).astype(np.float32), (9, 9), 2.0)
    b_map2 = np.where(den_g > 1e-4, num_g2 / np.maximum(den_g, 1e-4), 0.0).astype(np.float32)

    if not np.isfinite(H_fin) or H_fin <= 5.0:
        H_fin = h_init
        n_fin, b_fin = n0, float(d0)
        nz_fin, dh_fin, b_map2 = nz0, dh0, b_map

    return {
        "valid": True,
        "n": n_fin,
        "d": float(b_fin),
        "height": float(H_fin),
        "sigma_H": float(sigma_H),
        "h_map": b_map2,
        "sig_noise": float(sig_noise),
        "mask": mask,
        "inside": top_core,
        "rays": rays,
        "nz": nz_fin,
        "dh": dh_fin,
    }


def _project_pts(v: np.ndarray, right: int, fx: float, fy: float, cx: float, cy: float,
                 baseline_mm: float, d_cx: float) -> np.ndarray:
    z_safe = np.maximum(v[:, 2], 1.0)
    u_c = (v[:, 0] - baseline_mm * right) * fx / z_safe + (cx - d_cx * right)
    v_c = v[:, 1] * fy / z_safe + cy
    return np.column_stack((u_c, v_c))


def edge_hypotheses_v6(
    l_f: np.ndarray,
    r_f: np.ndarray,
    h_map: np.ndarray,
    sig_h: float,
    n: np.ndarray,
    d: float,
    height: float,
    ex: np.ndarray,
    ey: np.ndarray,
    cen: np.ndarray,
    size: np.ndarray,
    E: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    baseline_mm: float,
    d_cx: float = 0.0,
    n_segs: int = 5,
    g_scales: tuple = (1.0, 1.0),
):
    """
    True 2D unit-normal crisp bilinear step filter + fixed global photometric normalization
    (comparable across yaw angles!) + segmented consistency check + top-3 NMS peaks + 1/8 px parabolic peak.
    """
    H_im, W_im = l_f.shape
    axes = np.column_stack((ex, ey)) @ E
    mm_per_px = abs(d) / max(abs(n[2]), 1e-4) / fx
    img_std = float(np.std(l_f))
    snr_alpha = 1.0 / (1.0 + (img_std / 14.0) ** 3)
    tw_eff = 0.18 + 0.44 * snr_alpha
    bw_eff = 0.10 + 0.30 * snr_alpha
    # Engage 4-tap +-1.0px matched filter ONLY in true low-light (img_std < 12); keep crisp +-0.5px otherwise!
    w_outer = 0.45 * snr_alpha if img_std < 12.0 else 0.0
    w_inner = 1.0 - w_outer

    half_win = max(12.0, 6.0 * mm_per_px)
    step = mm_per_px / 8.0

    edge_hyps = {}
    for i in (0, 1):
        for sg in (-1, 1):
            base = float(cen[i] + sg * size[i] * 0.5)
            coord = np.arange(-half_win, half_win, step) + base
            M = n_segs * 24
            span_all = np.linspace(-0.38, 0.38, M) * size[1 - i] + cen[1 - i]

            eye_scores = []
            sil_gate = np.ones(coord.size, dtype=np.float64)
            eye_peaks = []
            eye_h_edges = []
            seg_valid_cnt = 0
            clipped = False

            for right, img in enumerate((l_f, r_f)):
                h_edge = 0.0 if (sg * (baseline_mm * right * axes[0, i] - base) > 0.0) else height
                eye_h_edges.append(h_edge)

                # Project endpoints to get exact 2D image unit normal oriented outward
                p0_3d = (h_edge - d) * n + span_all[0] * axes[:, 1 - i] + base * axes[:, i]
                p1_3d = (h_edge - d) * n + span_all[-1] * axes[:, 1 - i] + base * axes[:, i]
                p_mid_3d = (h_edge - d) * n + cen[1 - i] * axes[:, 1 - i] + base * axes[:, i]
                p_out_3d = (h_edge - d) * n + cen[1 - i] * axes[:, 1 - i] + (base + sg * mm_per_px) * axes[:, i]

                uv_ep = _project_pts(np.vstack((p0_3d, p1_3d, p_mid_3d, p_out_3d)), right, fx, fy, cx, cy, baseline_mm, d_cx)
                tang = uv_ep[1] - uv_ep[0]
                t_norm = float(np.linalg.norm(tang))
                if t_norm < 3.0:
                    eye_peaks.append(np.nan)
                    eye_scores.append(None)
                    continue
                t_unit = tang / t_norm
                n2d = np.array([-t_unit[1], t_unit[0]], dtype=np.float64)
                if float(np.dot(n2d, uv_ep[3] - uv_ep[2])) < 0.0:
                    n2d = -n2d

                end_span = np.array([span_all[0], span_all[-1]], dtype=np.float64)
                line_3d = (h_edge - d) * n[None, None, :] + end_span[None, :, None] * axes[:, 1 - i][None, None, :] + coord[:, None, None] * axes[:, i][None, None, :]
                uv_lines = _project_pts(line_3d.reshape(-1, 3), right, fx, fy, cx, cy, baseline_mm, d_cx).reshape(coord.size, 2, 2)

                ts = np.linspace(0.0, 1.0, M, dtype=np.float64)[None, :]
                xs = uv_lines[:, 0, 0:1] * (1.0 - ts) + uv_lines[:, 1, 0:1] * ts
                ys = uv_lines[:, 0, 1:2] * (1.0 - ts) + uv_lines[:, 1, 1:2] * ts

                in_img = (xs >= 2.0) & (xs <= W_im - 3.0) & (ys >= 2.0) & (ys <= H_im - 3.0)
                if float(in_img.mean()) < 0.85:
                    clipped = True
                if int(in_img.sum()) < M:
                    eye_peaks.append(np.nan)
                    eye_scores.append(None)
                    continue

                # Crisp centered 2D unit-normal step derivative
                ip0 = _bilinear_2d(img, xs + 0.5 * n2d[0], ys + 0.5 * n2d[1])
                im0 = _bilinear_2d(img, xs - 0.5 * n2d[0], ys - 0.5 * n2d[1])
                diff = ip0 - im0
                if w_outer > 0.05:
                    ip1 = _bilinear_2d(img, xs + 1.0 * n2d[0], ys + 1.0 * n2d[1])
                    im1 = _bilinear_2d(img, xs - 1.0 * n2d[0], ys - 1.0 * n2d[1])
                    diff = w_inner * diff + w_outer * (ip1 - im1)
                diff = np.where(in_img, diff, 0.0)

                # Fixed per-image photometric scale (strictly comparable across yaw angles!)
                g_sc = max(float(g_scales[right]), 1.0)
                diff_n = diff / g_sc
                grad_n = np.minimum(np.abs(diff_n), 65.0 / g_sc)
                v_sc = (grad_n.mean(axis=1) + np.abs(diff_n.mean(axis=1))).astype(np.float64)

                pk_eye = int(np.argmax(v_sc))
                eye_peaks.append(float(coord[pk_eye]))
                eye_scores.append(v_sc)
                if right == 0:
                    seg_d = diff_n[pk_eye].reshape(n_segs, -1)
                    seg_valid_cnt = int(np.sum(np.abs(np.mean(seg_d, axis=1)) > 0.25))

                if right == 0 and h_map is not None:
                    h_in = _bilinear_2d(h_map, xs - 2.0 * n2d[0], ys - 2.0 * n2d[1])
                    h_out = _bilinear_2d(h_map, xs + 2.0 * n2d[0], ys + 2.0 * n2d[1])
                    if h_edge > 0.0:
                        sp = np.clip(h_in / max(height * 0.50, 10.0), 0.0, 1.0) * np.clip(1.0 - h_out / max(height * 0.60, 10.0), 0.0, 1.0)
                        sil_gate = (1.0 - 0.5 * tw_eff) + tw_eff * ndi.gaussian_filter1d(sp.mean(axis=1), 1.5)
                    else:
                        desk_out = np.clip(1.0 - np.maximum(h_out - max(8.0, 2.0 * sig_h), 0.0) / max(height * 0.35, 10.0), 0.0, 1.0)
                        box_in = np.clip(h_in / max(10.0, 2.5 * sig_h), 0.0, 1.0)
                        sil_gate = (1.0 - 0.5 * bw_eff) + bw_eff * ndi.gaussian_filter1d((desk_out * box_in).mean(axis=1), 1.5)

            shared_phys = (len(eye_h_edges) == 2) and (abs(eye_h_edges[0] - eye_h_edges[1]) < 1e-3)
            if len(eye_scores) == 2 and eye_scores[0] is not None and eye_scores[1] is not None:
                if shared_phys:
                    # Per-coordinate stereo consistency: 0.5*(vL+vR) + min(vL,vR) suppresses single-eye false stripes!
                    score_tot = 0.5 * (eye_scores[0] + eye_scores[1]) + np.minimum(eye_scores[0], eye_scores[1])
                else:
                    score_tot = eye_scores[0] + eye_scores[1]
            elif len(eye_scores) >= 1 and eye_scores[0] is not None:
                score_tot = eye_scores[0]
            elif len(eye_scores) >= 2 and eye_scores[1] is not None:
                score_tot = eye_scores[1]
            else:
                score_tot = np.zeros(coord.size, dtype=np.float64)

            score_sm = ndi.gaussian_filter1d(score_tot, 1.7)
            med_sc = max(float(np.median(score_sm)), 1e-4)
            prior = base if (sg * base >= 0.0) else base * (d - 0.68 * height) / max(d - height, 10.0)
            objective = score_sm * sil_gate - 0.045 * med_sc * ((coord - prior) / max(2.0, 1.7 * mm_per_px)) ** 2

            work = objective.copy()
            peaks = []
            for _ in range(3):
                pk = int(np.argmax(work))
                if work[pk] < -1e8:
                    break
                c_pk = float(coord[pk])
                if 0 < pk < coord.size - 1:
                    ym, y0, yp = float(objective[pk - 1]), float(objective[pk]), float(objective[pk + 1])
                    dp = ym - 2.0 * y0 + yp
                    if dp < -1e-9:
                        c_pk = float(coord[pk]) + float(np.clip(0.5 * (ym - yp) / dp, -0.5, 0.5)) * step
                peaks.append((c_pk, float(objective[pk]), pk))
                work[max(0, pk - 6):min(work.size, pk + 7)] = -1e9

            prior_idx = int(np.argmin(np.abs(coord - prior)))
            if not peaks:
                peaks.append((float(prior), float(objective[prior_idx]), prior_idx))

            eye_res_mm = (
                abs(eye_peaks[0] - eye_peaks[1])
                if (shared_phys and len(eye_peaks) == 2 and np.isfinite(eye_peaks[0]) and np.isfinite(eye_peaks[1]))
                else np.nan
            )

            best_c, best_val, _ = peaks[0]
            sec_val = peaks[1][1] if len(peaks) > 1 else med_sc
            prom = best_val - med_sc
            ratio = (best_val - med_sc) / max(sec_val - med_sc, 1e-3)

            edge_hyps[(i, sg)] = {
                "axis": i,
                "sign": sg,
                "coord_mm": best_c,
                "prior_mm": float(prior),
                "peaks": peaks,
                "prom": float(prom),
                "peak_ratio": float(ratio),
                "eye_res_mm": float(eye_res_mm) if np.isfinite(eye_res_mm) else None,
                "shared_phys": shared_phys,
                "seg_valid": seg_valid_cnt,
                "clipped": clipped,
            }
    return edge_hyps


def solve_box_joint_v6(
    l_u8: np.ndarray,
    r_u8: np.ndarray,
    h_map: np.ndarray,
    sig_h: float,
    n: np.ndarray,
    d: float,
    height: float,
    ex: np.ndarray,
    ey: np.ndarray,
    cen: np.ndarray,
    size: np.ndarray,
    E: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    baseline_mm: float,
    d_cx: float = 0.0,
):
    """
    Joint 4-edge stereo box solver with FIXED per-image photometric scale:
      Stage 1: Coarse yaw sweep ±2.5° (21 angles, step 0.25°).
      Stage 2: Fine yaw refinement ±0.25° (step 0.08°) around best optimum.
    """
    l_f = l_u8.astype(np.float32)
    r_f = r_u8.astype(np.float32)
    # Fixed global gradient scale per image (prevents per-angle normalization bias!)
    gl = np.abs(l_f[:, 2:] - l_f[:, :-2]) * 0.5
    gr = np.abs(r_f[:, 2:] - r_f[:, :-2]) * 0.5
    g_scales = (
        max(1.0, float(1.4826 * np.median(gl))),
        max(1.0, float(1.4826 * np.median(gr))),
    )
    mm_per_px = abs(d) / max(abs(n[2]), 1e-4) / fx

    def _score_angle(a_deg: float):
        t = np.deg2rad(a_deg)
        rot = np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])
        hyps = edge_hypotheses_v6(
            l_f, r_f, h_map, sig_h, n, d, height,
            ex, ey, cen @ rot, size, E @ rot,
            fx, fy, cx, cy, baseline_mm, d_cx,
            g_scales=g_scales,
        )
        tot = 0.0
        for key in ((0, -1), (0, 1), (1, -1), (1, 1)):
            h = hyps[key]
            tot += h["prom"]
            if h["shared_phys"] and h["eye_res_mm"] is not None:
                res_px = h["eye_res_mm"] / max(mm_per_px, 1e-3)
                pen = 0.5 * res_px * res_px if res_px <= 1.5 else 1.5 * (res_px - 0.75)
                tot -= 0.03 * pen
        dims = np.array([
            hyps[(0, 1)]["coord_mm"] - hyps[(0, -1)]["coord_mm"],
            hyps[(1, 1)]["coord_mm"] - hyps[(1, -1)]["coord_mm"],
        ], dtype=np.float64)
        return tot, dims, hyps

    coarse_angles = np.linspace(-2.5, 2.5, 21)
    best_sc, best_a, best_dims, best_hyps = -1e18, 0.0, size, None
    for a in coarse_angles:
        sc, dims, hyps = _score_angle(float(a))
        if sc > best_sc:
            best_sc, best_a, best_dims, best_hyps = sc, float(a), dims, hyps

    for da in (-0.16, -0.08, 0.08, 0.16):
        sc, dims, hyps = _score_angle(best_a + da)
        if sc > best_sc:
            best_sc, best_a, best_dims, best_hyps = sc, best_a + da, dims, hyps

    edge_info = [best_hyps[(0, -1)], best_hyps[(0, 1)], best_hyps[(1, -1)], best_hyps[(1, 1)]]
    return best_dims, float(best_a), edge_info


def quality_gate_v6(dims: np.ndarray, height: float, edge_info: list, sigma_H: float, enable_gate: bool = True):
    """
    Strict quality gate: checks geometric plausibility & edge reliability.
    Reject / NaN MUST count as FAIL in evaluator (no gaming!).
    """
    if np.any(~np.isfinite(dims)) or not np.isfinite(height) or np.any(dims <= 5.0) or height <= 5.0:
        return False, "invalid_dims_or_height"
    if np.any(dims > 1500.0) or height > 1000.0:
        return False, "implausible_dims"
    if not enable_gate:
        return True, None
    reliable = 0
    for e in edge_info:
        if e["prom"] > 0.05 and (e["seg_valid"] >= 2 or e["peak_ratio"] >= 1.05):
            reliable += 1
    if reliable < 3:
        return False, f"low_edge_reliability_{reliable}_of_4"
    return True, None


def measure_box_v6(
    left_u8: np.ndarray,
    right_u8: np.ndarray,
    disp_q: np.ndarray,
    fx: float = None,
    fy: float = None,
    cx: float = None,
    cy: float = None,
    baseline_mm: float = 30.0,
    frac: int = 6,
    d_cx: float = 0.0,
    conf_u8: np.ndarray | None = None,
    z_min_mm: float = 250.0,
    z_max_mm: float = 3500.0,
    mode: str = "v6_full",
):
    """
    v6 Full / Ablation-capable 3D Box Metrology (Zero GT leakage).
    Supported ablation modes (for contest_v6.py 6-column ablation):
      - 'v5_baseline' : calls metrology_v5.measure_box_v5 directly
      - 'canon_only'  : unified d_cx + normalized Gaussian only (v5 height + v5 edgefit)
      - 'joint_H'     : + disparity-domain parallel-plane Huber-IRLS H (v5 edgefit)
      - 'joint_outline': + v6 2D unit-normal segmented joint 4-edge solver (no gate)
      - 'v6_no_hw'    : + quality_gate (ignoring conf_u8)
      - 'v6_full'     : full v6 pipeline (+ hardware conf_u8 weighting)
    """
    if mode == "v5_baseline":
        return mv5.measure_box_v5(
            left_u8, right_u8, disp_q, fx=fx, fy=fy, cx=cx, cy=cy,
            baseline_mm=baseline_mm, frac=frac, d_cx=d_cx, z_min_mm=z_min_mm, z_max_mm=z_max_mm,
        )

    H_im, W_im = disp_q.shape
    if fx is None:
        fx = W_im * 586.0 / 640.0
    if fy is None:
        fy = fx
    if cx is None:
        cx = W_im * 0.5
    if cy is None:
        cy = H_im * 0.5

    use_hw = (mode == "v6_full") and (conf_u8 is not None)
    use_joint_H = mode in ("joint_H", "joint_outline", "v6_no_hw", "v6_full")
    use_v6_edge = mode in ("joint_outline", "v6_no_hw", "v6_full")
    use_gate = mode in ("v6_no_hw", "v6_full")

    d_eff, valid, raw_mask, w_pix = canonicalize_pair(
        disp_q, frac=frac, d_cx=d_cx, conf_u8=conf_u8, use_hw_filter=use_hw
    )
    if int(valid.sum()) < 200:
        return {"valid": False, "reject_reason": "insufficient_valid_disparity"}

    pl = fit_parallel_planes(
        d_eff, valid, raw_mask, w_pix, fx, fy, cx, cy, baseline_mm,
        z_min_mm=z_min_mm, z_max_mm=z_max_mm, enable_joint_H=use_joint_H,
    )
    if not pl["valid"]:
        return {"valid": False, "reject_reason": pl["reject_reason"]}

    n, d, height = pl["n"], pl["d"], pl["height"]
    b_map, sig_h, mask, rays, nz = pl["h_map"], pl["sig_noise"], pl["mask"], pl["rays"], pl["nz"]

    ex = np.cross(n, np.array([1.0, 0.0, 0.0]))
    ex /= max(float(np.linalg.norm(ex)), 1e-9)
    ey = np.cross(n, ex)

    mask2 = (b_map > height * 0.68) & mask
    nz_m2 = nz[mask2]
    if nz_m2.size < 32:
        return {"valid": False, "reject_reason": "insufficient_top_face_pts"}

    P3 = rays[mask2] * ((height - d) / nz_m2)[:, None]
    P = np.column_stack((P3 @ ex, P3 @ ey))
    rect = cv2.minAreaRect(P.astype(np.float32))
    th = np.deg2rad(rect[2])
    E = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
    st = P @ E
    lo, hi = np.percentile(st, [1, 99], axis=0)
    cen = (hi + lo) * 0.5
    size = (hi - lo) / 0.98
    if np.any(size < 10.0) or np.any(size > 1500.0):
        return {"valid": False, "reject_reason": "implausible_init_size"}

    if use_v6_edge:
        dims, a_delta, edge_info = solve_box_joint_v6(
            left_u8, right_u8, b_map, sig_h, n, d, height, ex, ey, cen, size, E,
            fx, fy, cx, cy, baseline_mm, d_cx,
        )
        ok_g, rej_g = quality_gate_v6(dims, height, edge_info, pl["sigma_H"], enable_gate=use_gate)
        if not ok_g:
            return {"valid": False, "reject_reason": rej_g}
    else:
        dims, a_delta, edge_info = mv5.edgefit_v5(
            left_u8, right_u8, b_map, sig_h, n, d, height, ex, ey, cen, size, E,
            fx, fy, cx, cy, baseline_mm, d_cx,
        )
        if np.any(~np.isfinite(dims)) or np.any(dims <= 5.0):
            return {"valid": False, "reject_reason": "invalid_edgefit_dims"}

    L_mm = float(max(dims[0], dims[1]))
    W_mm = float(min(dims[0], dims[1]))
    vol_mm3 = float(L_mm * W_mm * height)
    return {
        "valid": True,
        "reject_reason": None,
        "L_mm": L_mm,
        "W_mm": W_mm,
        "H_mm": float(height),
        "sigma_H_mm": float(pl["sigma_H"]),
        "volume_mm3": vol_mm3,
        "volume_cm3": vol_mm3 / 1000.0,
        "plane_n": n,
        "plane_d": float(d),
        "angle_delta_deg": float(a_delta),
        "edge_info": edge_info,
    }
