"""Main entry point `observe(corners, cam, eyes)` for per-face binocular photometric residuals."""

from __future__ import annotations

import math
from typing import Any

import numpy as np

from .geometry import (
    FacePlane,
    StereoCamera,
    extract_face_planes,
    resolve_patch_geometry,
    sample_interior_patch_centers,
)
from .photometry import _make_patch_weights, check_face_2d_periodicity, match_patch, smooth_roi_3x3
from .types import FaceObservation, FacePhaseConfig, PatchObservation


def _robust_face_estimate(
    deltas: np.ndarray,
    sigmas: np.ndarray,
    cfg: FacePhaseConfig,
) -> tuple[float, float, np.ndarray, float]:
    """Robust constant estimate via median initialization + Tukey biweight IRLS.

    Returns (delta_est, mad_sigma, inlier_mask, inv_var_sum).
    """
    med = float(np.median(deltas))
    abs_dev = np.abs(deltas - med)
    mad_sigma = 1.4826 * float(np.median(abs_dev))
    scale = max(0.08, mad_sigma)

    # Initial inlier mask
    inlier_tol = max(0.25, min(0.75, 3.0 * scale))
    inliers = abs_dev <= inlier_tol

    base_w = 1.0 / (sigmas * sigmas + cfg.sigma_floor_px * cfg.sigma_floor_px)
    est = med
    c_tukey = 4.685 * scale
    for _ in range(5):
        r = deltas - est
        u = r / max(1e-6, c_tukey)
        tukey = np.where(np.abs(u) < 1.0, (1.0 - u * u) ** 2, 0.0)
        w = base_w * tukey
        w_sum = float(w.sum())
        if w_sum <= 1e-12:
            break
        est = float(np.dot(w, deltas) / w_sum)

    # Final MAD & inlier mask around converged estimate
    final_dev = np.abs(deltas - est)
    final_mad = 1.4826 * float(np.median(final_dev))
    final_tol = max(0.25, min(0.75, 3.0 * max(0.08, final_mad)))
    inliers = final_dev <= final_tol

    if np.any(inliers):
        r_in = deltas[inliers] - est
        u_in = r_in / max(1e-6, 4.685 * max(0.08, final_mad))
        tukey_in = np.where(np.abs(u_in) < 1.0, (1.0 - u_in * u_in) ** 2, 0.0)
        w_in = base_w[inliers] * np.maximum(tukey_in, 0.1)
        w_sum = float(w_in.sum())
        if w_sum > 1e-12:
            est = float(np.dot(w_in, deltas[inliers]) / w_sum)
            inv_var = float(np.sum(base_w[inliers]))
        else:
            inv_var = float(np.sum(base_w[inliers]))
    else:
        inv_var = 0.0

    return est, final_mad, inliers, inv_var


def _fit_inplane_gradient(
    coords_st: np.ndarray,
    deltas: np.ndarray,
    sigmas: np.ndarray,
) -> tuple[float, float] | None:
    """Weighted linear fit delta_d(s, t) = c0 + gs*s + gt*t on inlier patches if well-conditioned."""
    if deltas.size < 6:
        return None
    s = coords_st[:, 0]
    t = coords_st[:, 1]
    # Require non-degenerate 2D span on the face
    if float(np.ptp(s)) < 0.18 or float(np.ptp(t)) < 0.18:
        return None
    A = np.column_stack([np.ones_like(s), s, t])
    w = 1.0 / (sigmas * sigmas + 0.01 * 0.01)
    AtW = A.T * w[None, :]
    M = AtW @ A
    try:
        cond = float(np.linalg.cond(M))
        if not math.isfinite(cond) or cond > 1e4:
            return None
        sol = np.linalg.solve(M, AtW @ deltas)
    except np.linalg.LinAlgError:
        return None
    if not np.all(np.isfinite(sol)):
        return None
    return (float(sol[1]), float(sol[2]))


def _diagnose_rejection(
    n_candidates: int,
    reject_counts: dict[str, int],
    cfg: FacePhaseConfig,
) -> str:
    """Choose the primary physically meaningful rejection reason for an untrusted face."""
    n_low_tex = reject_counts.get("low_texture", 0) + reject_counts.get("saturated", 0)
    n_rep = reject_counts.get("repetitive", 0) + reject_counts.get("ambiguous_peak", 0)
    n_large = reject_counts.get("large_deviation", 0)
    n_low_zncc = reject_counts.get("low_zncc", 0) + reject_counts.get("bad_gain", 0) + reject_counts.get("diverged", 0) + reject_counts.get("low_conditioning", 0)

    if n_candidates < cfg.min_valid_patches:
        return "insufficient_interior"

    n_textured = max(0, n_candidates - n_low_tex)
    if n_textured < cfg.min_valid_patches:
        return "low_texture"
    if n_rep > 0 and (n_rep / float(n_textured)) >= cfg.max_repetitive_fraction:
        return "repetitive_pattern"
    if n_large >= max(n_rep, n_low_zncc) and n_large > 0:
        return "large_deviation"
    if n_rep >= max(n_large, n_low_zncc) and n_rep > 0:
        return "repetitive_pattern"
    if n_low_zncc > 0:
        return "low_correlation"
    return "insufficient_valid_patches"


def _observe_single_face(
    face: FacePlane,
    left_u8: np.ndarray,
    right_u8: np.ndarray,
    cam: StereoCamera,
    cfg: FacePhaseConfig,
    r_p: int,
    edge_guard: float,
    weights: np.ndarray,
    return_patches: bool,
) -> FaceObservation:
    disp_grad = (float(face.a_u), float(face.a_v))

    if not face.visible:
        return FaceObservation(
            face_id=face.face_id,
            name=face.name,
            axis=face.axis,
            side=face.side,
            corner_indices=face.corner_indices,
            visible=False,
            trusted=False,
            reason="back_facing",
            delta_d_px=None,
            sigma_px=None,
            mad_px=None,
            n_candidates=0,
            n_valid_patches=0,
            n_inlier_patches=0,
            mean_zncc=None,
            cos_incidence=float(face.cos_incidence),
            disp_gradient_uv=disp_grad,
            plane_residual_grad_st=None,
            reject_counts={},
            patches=(),
        )

    if not face.in_frame:
        return FaceObservation(
            face_id=face.face_id,
            name=face.name,
            axis=face.axis,
            side=face.side,
            corner_indices=face.corner_indices,
            visible=True,
            trusted=False,
            reason="out_of_frame",
            delta_d_px=None,
            sigma_px=None,
            mad_px=None,
            n_candidates=0,
            n_valid_patches=0,
            n_inlier_patches=0,
            mean_zncc=None,
            cos_incidence=float(face.cos_incidence),
            disp_gradient_uv=disp_grad,
            plane_residual_grad_st=None,
            reject_counts={},
            patches=(),
        )

    centers_uv, coords_st, d_models = sample_interior_patch_centers(face, cam, cfg, r_p, edge_guard)
    n_cand = int(centers_uv.shape[0])
    if n_cand < cfg.min_valid_patches:
        return FaceObservation(
            face_id=face.face_id,
            name=face.name,
            axis=face.axis,
            side=face.side,
            corner_indices=face.corner_indices,
            visible=True,
            trusted=False,
            reason="insufficient_interior",
            delta_d_px=None,
            sigma_px=None,
            mad_px=None,
            n_candidates=n_cand,
            n_valid_patches=0,
            n_inlier_patches=0,
            mean_zncc=None,
            cos_incidence=float(face.cos_incidence),
            disp_gradient_uv=disp_grad,
            plane_residual_grad_st=None,
            reject_counts={},
            patches=(),
        )

    # Smooth only the tight left-image ROI covering all candidate patches (+1 px for central gx)
    roi_x0 = int(centers_uv[:, 0].min()) - r_p - 1
    roi_x1 = int(centers_uv[:, 0].max()) + r_p + 2
    roi_y0 = int(centers_uv[:, 1].min()) - r_p - 1
    roi_y1 = int(centers_uv[:, 1].max()) + r_p + 2
    left_smooth = smooth_roi_3x3(left_u8, roi_x0, roi_x1, roi_y0, roi_y1)

    reject_counts: dict[str, int] = {}
    valid_records: list[tuple[int, int, float, float, float, float, float, float, float, float]] = []

    for k in range(n_cand):
        u_c = int(centers_uv[k, 0])
        v_c = int(centers_uv[k, 1])
        res = match_patch(
            left_u8=left_u8,
            right_u8=right_u8,
            left_smooth=left_smooth,
            roi_x0=roi_x0,
            roi_y0=roi_y0,
            u_c=u_c,
            v_c=v_c,
            r_p=r_p,
            weights=weights,
            face=face,
            cam=cam,
            cfg=cfg,
        )
        if not res.ok:
            reject_counts[res.reason] = reject_counts.get(res.reason, 0) + 1
        else:
            valid_records.append(
                (
                    u_c,
                    v_c,
                    float(coords_st[k, 0]),
                    float(coords_st[k, 1]),
                    float(d_models[k]),
                    res.delta_d_px,
                    res.sigma_px,
                    res.zncc,
                    res.gain,
                    res.bias,
                )
            )

    n_valid = len(valid_records)
    n_low_tex = reject_counts.get("low_texture", 0) + reject_counts.get("saturated", 0)
    n_rep = reject_counts.get("repetitive", 0) + reject_counts.get("ambiguous_peak", 0)
    n_textured = max(0, n_cand - n_low_tex)

    # Face-level repetitive pattern veto:
    # (1) majority of textured interior patches flagged locally, OR
    # (2) perspective-unwarped 2D face interior exhibits strong global periodicity
    #     (catches rotated checkerboards / diagonal stripes on slanted faces).
    if (n_textured > 0 and (n_rep / float(n_textured)) >= cfg.max_repetitive_fraction) or (
        n_textured >= cfg.min_valid_patches and check_face_2d_periodicity(left_u8, face, cam, cfg)
    ):
        return FaceObservation(
            face_id=face.face_id,
            name=face.name,
            axis=face.axis,
            side=face.side,
            corner_indices=face.corner_indices,
            visible=True,
            trusted=False,
            reason="repetitive_pattern",
            delta_d_px=None,
            sigma_px=None,
            mad_px=None,
            n_candidates=n_cand,
            n_valid_patches=n_valid,
            n_inlier_patches=0,
            mean_zncc=None,
            cos_incidence=float(face.cos_incidence),
            disp_gradient_uv=disp_grad,
            plane_residual_grad_st=None,
            reject_counts=reject_counts,
            patches=(),
        )

    if n_valid < cfg.min_valid_patches:
        reason = _diagnose_rejection(n_cand, reject_counts, cfg)
        return FaceObservation(
            face_id=face.face_id,
            name=face.name,
            axis=face.axis,
            side=face.side,
            corner_indices=face.corner_indices,
            visible=True,
            trusted=False,
            reason=reason,
            delta_d_px=None,
            sigma_px=None,
            mad_px=None,
            n_candidates=n_cand,
            n_valid_patches=n_valid,
            n_inlier_patches=0,
            mean_zncc=None,
            cos_incidence=float(face.cos_incidence),
            disp_gradient_uv=disp_grad,
            plane_residual_grad_st=None,
            reject_counts=reject_counts,
            patches=(),
        )

    uv_arr = np.array([[r[0], r[1]] for r in valid_records], dtype=np.float64)
    st_arr = np.array([[r[2], r[3]] for r in valid_records], dtype=np.float64)
    deltas = np.array([r[5] for r in valid_records], dtype=np.float64)
    sigmas = np.array([r[6] for r in valid_records], dtype=np.float64)
    znccs = np.array([r[7] for r in valid_records], dtype=np.float64)

    delta_est, mad_px, inliers, inv_var = _robust_face_estimate(deltas, sigmas, cfg)
    n_inliers = int(np.count_nonzero(inliers))
    n_outliers = n_valid - n_inliers
    if n_outliers > 0:
        reject_counts["outlier"] = n_outliers

    patch_obs: tuple[PatchObservation, ...] = ()
    if return_patches:
        patch_obs = tuple(
            PatchObservation(
                u=float(rec[0]),
                v=float(rec[1]),
                s=rec[2],
                t=rec[3],
                d_model_px=rec[4],
                delta_d_px=rec[5],
                sigma_px=rec[6],
                zncc=rec[7],
                gain=rec[8],
                bias=rec[9],
                inlier=bool(inliers[i]),
            )
            for i, rec in enumerate(valid_records)
        )

    # Check consensus quality
    if abs(delta_est) > cfg.max_delta_px:
        return FaceObservation(
            face_id=face.face_id,
            name=face.name,
            axis=face.axis,
            side=face.side,
            corner_indices=face.corner_indices,
            visible=True,
            trusted=False,
            reason="large_deviation",
            delta_d_px=None,
            sigma_px=None,
            mad_px=float(mad_px),
            n_candidates=n_cand,
            n_valid_patches=n_valid,
            n_inlier_patches=n_inliers,
            mean_zncc=float(znccs[inliers].mean()) if n_inliers > 0 else None,
            cos_incidence=float(face.cos_incidence),
            disp_gradient_uv=disp_grad,
            plane_residual_grad_st=None,
            reject_counts=reject_counts,
            patches=patch_obs,
        )

    inlier_frac = n_inliers / float(n_valid)
    if (
        n_inliers < cfg.min_valid_patches
        or inlier_frac < cfg.min_inlier_fraction
        or mad_px > cfg.max_face_mad_px
    ):
        return FaceObservation(
            face_id=face.face_id,
            name=face.name,
            axis=face.axis,
            side=face.side,
            corner_indices=face.corner_indices,
            visible=True,
            trusted=False,
            reason="inconsistent_patches",
            delta_d_px=None,
            sigma_px=None,
            mad_px=float(mad_px),
            n_candidates=n_cand,
            n_valid_patches=n_valid,
            n_inlier_patches=n_inliers,
            mean_zncc=float(znccs[inliers].mean()) if n_inliers > 0 else None,
            cos_incidence=float(face.cos_incidence),
            disp_gradient_uv=disp_grad,
            plane_residual_grad_st=None,
            reject_counts=reject_counts,
            patches=patch_obs,
        )

    # Require minimal spatial extent of inliers so a single local blotch cannot represent a whole face
    uv_in = uv_arr[inliers]
    spatial_span = math.hypot(float(np.ptp(uv_in[:, 0])), float(np.ptp(uv_in[:, 1])))
    if spatial_span < cfg.min_spatial_span_px:
        return FaceObservation(
            face_id=face.face_id,
            name=face.name,
            axis=face.axis,
            side=face.side,
            corner_indices=face.corner_indices,
            visible=True,
            trusted=False,
            reason="insufficient_valid_patches",
            delta_d_px=None,
            sigma_px=None,
            mad_px=float(mad_px),
            n_candidates=n_cand,
            n_valid_patches=n_valid,
            n_inlier_patches=n_inliers,
            mean_zncc=float(znccs[inliers].mean()),
            cos_incidence=float(face.cos_incidence),
            disp_gradient_uv=disp_grad,
            plane_residual_grad_st=None,
            reject_counts=reject_counts,
            patches=patch_obs,
        )

    # Honest face-level uncertainty combining propagated local precision and inter-patch scatter
    sigma_photo = math.sqrt(1.0 / max(1e-12, inv_var))
    # Slight overlap inflation (~1.25x) since stride can be ~1.15 * r_p
    sigma_photo *= 1.25
    sigma_scatter = max(mad_px, 0.01) / math.sqrt(float(n_inliers))
    sigma_face = math.sqrt(
        sigma_photo * sigma_photo + sigma_scatter * sigma_scatter + cfg.sigma_floor_px * cfg.sigma_floor_px
    )

    grad_st = _fit_inplane_gradient(st_arr[inliers], deltas[inliers], sigmas[inliers])

    return FaceObservation(
        face_id=face.face_id,
        name=face.name,
        axis=face.axis,
        side=face.side,
        corner_indices=face.corner_indices,
        visible=True,
        trusted=True,
        reason="ok",
        delta_d_px=float(delta_est),
        sigma_px=float(sigma_face),
        mad_px=float(mad_px),
        n_candidates=n_cand,
        n_valid_patches=n_valid,
        n_inlier_patches=n_inliers,
        mean_zncc=float(znccs[inliers].mean()),
        cos_incidence=float(face.cos_incidence),
        disp_gradient_uv=disp_grad,
        plane_residual_grad_st=grad_st,
        reject_counts=reject_counts,
        patches=patch_obs,
    )


def observe(
    corners: np.ndarray,
    cam: dict[str, Any],
    eyes: tuple[np.ndarray, np.ndarray],
    *,
    return_patches: bool = False,
    config: FacePhaseConfig | None = None,
) -> tuple[FaceObservation, ...]:
    """Observe per-face binocular photometric disparity residuals (d_obs - d_model).

    Args:
      corners: (8, 3) float array of estimated cuboid corners in left-camera mm
               with binary indexing (+1 vertical UP, +2 axis 1, +4 axis 2).
      cam:     Stereo camera dict with keys fx, fy, cx, cy, baseline_mm, d_cx
               (width/height optional; inferred from eyes[0].shape).
      eyes:    Tuple (left, right) of rectified uint8 grayscale images (H, W).
      return_patches: If True, include stable patch-level observations per face
               to support downstream in-plane disparity gradient estimation.
      config:  Optional FacePhaseConfig overriding numerical thresholds.

    Returns:
      Tuple of 6 FaceObservation records (one per cuboid face). Contains only
      photometric disparity residuals and observability; emits no absolute
      dimensions and no release/publish authority.
    """
    if not isinstance(eyes, (tuple, list)) or len(eyes) != 2:
        raise ValueError("eyes must be a 2-tuple of (left, right) uint8 grayscale images")
    left_u8, right_u8 = eyes[0], eyes[1]
    if (
        not isinstance(left_u8, np.ndarray)
        or not isinstance(right_u8, np.ndarray)
        or left_u8.ndim != 2
        or right_u8.ndim != 2
        or left_u8.dtype != np.uint8
        or right_u8.dtype != np.uint8
        or left_u8.shape != right_u8.shape
    ):
        raise ValueError("eyes must contain matching 2D uint8 grayscale arrays")

    h, w = left_u8.shape
    camera = StereoCamera.from_dict(cam, width=w, height=h)
    cfg = FacePhaseConfig() if config is None else config

    faces = extract_face_planes(corners, camera, cfg)
    r_p, edge_guard = resolve_patch_geometry(camera, cfg)
    weights = _make_patch_weights(r_p)

    return tuple(
        _observe_single_face(
            face=f,
            left_u8=left_u8,
            right_u8=right_u8,
            cam=camera,
            cfg=cfg,
            r_p=r_p,
            edge_guard=edge_guard,
            weights=weights,
            return_patches=return_patches,
        )
        for f in faces
    )
