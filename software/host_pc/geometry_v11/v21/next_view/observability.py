"""Pose-depth coupled observability via Schur-complement Fisher information.

Mathematical Model
------------------
Shared target parameters theta in R^6:
    theta = [L, W, H, c_bx, c_by, c_bz]^T
where (L, W, H) are the box dimensions (mm) and c_b is the nominal stationary
box bottom center in left-rectified camera coordinates (mm).

Per-view nuisance pose parameters p_k in R^6 (in view k's local upright frame):
    p_k = [dt_0, dt_1, dt_2, d_omega_0, d_omega_1, d_omega_2]^T
where:
  - (dt_0, dt_1): horizontal pivot slip along support plane (moderate prior)
  - dt_2: vertical slip along up_axis (tight floor-contact prior)
  - (d_omega_0, d_omega_1): small roll/pitch tilt around horizontal axes (tight prior)
  - d_omega_2: yaw around up_axis (unconstrained / flat prior)

Because observations in view k depend only on (theta, p_k), the multi-view
nuisance Hessian H_pp is strictly block-diagonal. Eliminating every view's
nuisance pose DOFs via the exact Schur complement gives an additive per-view
effective information matrix on theta:
    I_eff^(k) = H_tt^(k) - H_tp^(k) (H_pp^(k) + Lambda_p)^(-1) H_pt^(k)
    I_total   = sum_k I_eff^(k) + Lambda_0
    Sigma     = I_total^(-1)
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Mapping
import numpy as np

from .contracts import BoxModel, CameraModel, PlannerConfig
from .geometry import (
    CORNER_LOCAL_XI,
    CUBOID_EDGE_A,
    CUBOID_EDGE_B,
    FACE_NAMES,
    _FACE_CORNER_IDS,
    _FACE_EDGE_IDS,
    BatchedFaces,
    FaceVisibility,
    inspect_all_faces,
    inspect_all_faces_from_corners,
    inspect_faces_batch,
    local_to_world,
    project_stereo,
)


@dataclass(frozen=True)
class ObservabilitySummary:
    rel_std_L: float
    rel_std_W: float
    rel_std_H: float
    rel_std_D: float
    rel_std_V: float
    worst_rel_std: float
    rms_rel_std: float
    composite_risk: float
    limiting_factors: tuple[str, ...]

    def to_dict(self) -> dict[str, object]:
        return {
            "rel_std_L": round(self.rel_std_L, 6),
            "rel_std_W": round(self.rel_std_W, 6),
            "rel_std_H": round(self.rel_std_H, 6),
            "rel_std_D": round(self.rel_std_D, 6),
            "rel_std_V": round(self.rel_std_V, 6),
            "worst_rel_std": round(self.worst_rel_std, 6),
            "rms_rel_std": round(self.rms_rel_std, 6),
            "composite_risk": round(self.composite_risk, 6),
            "limiting_factors": list(self.limiting_factors),
        }


@dataclass(frozen=True)
class ProposalWorkspace:
    """Invariants shared across all rotated candidate views within one propose() call."""

    dims_mm: np.ndarray
    center_mm: np.ndarray
    L: float
    W: float
    H: float
    dist_mm: float
    g_D: np.ndarray
    g_V: np.ndarray
    lambda_p: np.ndarray
    prior_info: np.ndarray
    corner_rho_skew: np.ndarray  # (8, 3, 3)
    win_area: float
    inv_var_edge_base: float


def build_proposal_workspace(box: BoxModel, cam: CameraModel, cfg: PlannerConfig) -> ProposalWorkspace:
    L, W, H = float(box.dims_mm[0]), float(box.dims_mm[1]), float(box.dims_mm[2])
    center = box.center_mm
    vec_d = center - cam.midpoint_mm
    dist = max(1.0, float(np.sqrt(vec_d[0] * vec_d[0] + vec_d[1] * vec_d[1] + vec_d[2] * vec_d[2])))
    r_hat = vec_d / dist
    g_D = np.zeros(6, dtype=np.float64)
    g_D[2] = 0.5 * float(np.dot(r_hat, box.up_axis))
    g_D[3:6] = r_hat
    g_V = np.array([1.0 / L, 1.0 / W, 1.0 / H, 0.0, 0.0, 0.0], dtype=np.float64)

    inv_h2 = 1.0 / max(1e-6, cfg.pivot_slip_horiz_mm ** 2)
    inv_v2 = 1.0 / max(1e-6, cfg.pivot_slip_vert_mm ** 2)
    inv_tilt2 = 1.0 / max(1e-10, np.deg2rad(cfg.tilt_prior_deg) ** 2)
    inv_yaw2 = 1.0 / max(1e-10, np.deg2rad(cfg.yaw_prior_deg) ** 2)
    lambda_p = np.diag([inv_h2, inv_h2, inv_v2, inv_tilt2, inv_tilt2, inv_yaw2])

    prior_info = weak_prior_information(box, cam, cfg)

    rho = CORNER_LOCAL_XI * box.dims_mm[None, :]
    rho_skew = np.zeros((8, 3, 3), dtype=np.float64)
    rho_skew[:, 0, 1] = -rho[:, 2]
    rho_skew[:, 0, 2] = rho[:, 1]
    rho_skew[:, 1, 0] = rho[:, 2]
    rho_skew[:, 1, 2] = -rho[:, 0]
    rho_skew[:, 2, 0] = -rho[:, 1]
    rho_skew[:, 2, 1] = rho[:, 0]

    return ProposalWorkspace(
        dims_mm=box.dims_mm,
        center_mm=center,
        L=L,
        W=W,
        H=H,
        dist_mm=dist,
        g_D=g_D,
        g_V=g_V,
        lambda_p=lambda_p,
        prior_info=prior_info,
        corner_rho_skew=rho_skew,
        win_area=(2.0 * cam.win_half_x) * (2.0 * cam.win_half_y),
        inv_var_edge_base=1.0 / max(1e-6, cfg.sigma_edge_px * cfg.sigma_edge_px),
    )


def point_jacobian_3d(box: BoxModel, local_xi: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Compute dX/dtheta (3, 6) and dX/dp_k (3, 6) for a box point at local_xi=(xi_L, xi_W, xi_H)."""
    xi0, xi1, xi2 = float(local_xi[0]), float(local_xi[1]), float(local_xi[2])
    L, W, H = box.dims_mm
    e0, e1, e2 = box.axes[0], box.axes[1], box.axes[2]
    E = box.axes.T

    J_theta = np.zeros((3, 6), dtype=np.float64)
    J_theta[:, 0] = xi0 * e0
    J_theta[:, 1] = xi1 * e1
    J_theta[:, 2] = xi2 * e2
    J_theta[:, 3:6] = np.eye(3, dtype=np.float64)

    rho = np.array([xi0 * L, xi1 * W, xi2 * H], dtype=np.float64)
    rho_skew = np.array(
        [
            [0.0, -rho[2], rho[1]],
            [rho[2], 0.0, -rho[0]],
            [-rho[1], rho[0], 0.0],
        ],
        dtype=np.float64,
    )
    J_p = np.zeros((3, 6), dtype=np.float64)
    J_p[:, 0:3] = E
    J_p[:, 3:6] = -E @ rho_skew
    return J_theta, J_p


def _corner_jacobians_3d(axes: np.ndarray, corner_rho_skew: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Compute dX/dtheta (8, 3, 6) and dX/dp_k (8, 3, 6) for all 8 cuboid corners."""
    E = axes.T  # (3, 3)
    J_t = np.zeros((8, 3, 6), dtype=np.float64)
    J_t[:, :, 0] = CORNER_LOCAL_XI[:, 0:1] * axes[0][None, :]
    J_t[:, :, 1] = CORNER_LOCAL_XI[:, 1:2] * axes[1][None, :]
    J_t[:, :, 2] = CORNER_LOCAL_XI[:, 2:3] * axes[2][None, :]
    J_t[:, 0, 3] = 1.0
    J_t[:, 1, 4] = 1.0
    J_t[:, 2, 5] = 1.0

    J_p = np.empty((8, 3, 6), dtype=np.float64)
    J_p[:, :, 0:3] = E[None, :, :]
    # -E @ rho_skew for all 8 corners using a single matmul
    J_p[:, :, 3:6] = -np.matmul(E, corner_rho_skew)
    return J_t, J_p


def _batch_point_jacobians_3d(box: BoxModel, local_xis: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Vectorized dX/dtheta (N, 3, 6) and dX/dp_k (N, 3, 6) for N box local points."""
    N = local_xis.shape[0]
    E = box.axes.T

    J_t = np.zeros((N, 3, 6), dtype=np.float64)
    J_t[:, :, 0] = local_xis[:, 0:1] * box.axes[0][None, :]
    J_t[:, :, 1] = local_xis[:, 1:2] * box.axes[1][None, :]
    J_t[:, :, 2] = local_xis[:, 2:3] * box.axes[2][None, :]
    J_t[:, 0, 3] = 1.0
    J_t[:, 1, 4] = 1.0
    J_t[:, 2, 5] = 1.0

    rho = local_xis * box.dims_mm[None, :]
    rho_skew = np.zeros((N, 3, 3), dtype=np.float64)
    rho_skew[:, 0, 1] = -rho[:, 2]
    rho_skew[:, 0, 2] = rho[:, 1]
    rho_skew[:, 1, 0] = rho[:, 2]
    rho_skew[:, 1, 2] = -rho[:, 0]
    rho_skew[:, 2, 0] = -rho[:, 1]
    rho_skew[:, 2, 1] = rho[:, 0]

    J_p = np.empty((N, 3, 6), dtype=np.float64)
    J_p[:, :, 0:3] = E[None, :, :]
    J_p[:, :, 3:6] = -np.matmul(E, rho_skew)
    return J_t, J_p


def _unique_visible_edge_ids(
    faces: Mapping[str, FaceVisibility],
    face_q: Mapping[str, float],
) -> tuple[list[int], list[int], list[float]]:
    """Collect deduplicated visible cuboid corner-index edges (a_id, b_id, weight)."""
    edge_map: dict[tuple[int, int], tuple[int, int, float]] = {}

    for name in FACE_NAMES:
        fv = faces[name]
        if not fv.visible_binocular:
            continue
        fq = float(face_q.get(name, 1.0)) if face_q else 1.0
        if fq <= 0.0:
            continue
        inc_w = (fv.cos_incidence - 0.05) / 0.30
        if inc_w < 0.0:
            inc_w = 0.0
        elif inc_w > 1.0:
            inc_w = 1.0
        ap_w = (fv.aperture_px - 3.0) / 15.0
        if ap_w < 0.0:
            ap_w = 0.0
        elif ap_w > 1.0:
            ap_w = 1.0
        w_face = fq * (0.25 + 0.75 * inc_w) * ap_w
        if w_face <= 1e-4:
            continue

        cids = _FACE_CORNER_IDS[(fv.axis_idx, fv.sign >= 0.0)]
        for i in range(4):
            a = cids[i]
            b = cids[(i + 1) & 3]
            key = (a, b) if a < b else (b, a)
            if key not in edge_map:
                edge_map[key] = (a, b, w_face)
            else:
                pa, pb, prev_w = edge_map[key]
                hi_w = prev_w if prev_w >= w_face else w_face
                lo_w = w_face if prev_w >= w_face else prev_w
                new_w = hi_w + 0.35 * lo_w
                edge_map[key] = (pa, pb, 1.35 if new_w > 1.35 else new_w)

    a_ids: list[int] = []
    b_ids: list[int] = []
    weights: list[float] = []
    for pa, pb, w in edge_map.values():
        a_ids.append(pa)
        b_ids.append(pb)
        weights.append(w)
    return a_ids, b_ids, weights


def view_effective_information_fast(
    box: BoxModel,
    cam: CameraModel,
    cfg: PlannerConfig,
    ws: ProposalWorkspace,
    corners_3d: np.ndarray,
    corners_left: np.ndarray,
    corners_right: np.ndarray,
    corners_z: np.ndarray,
    *,
    view_quality: float = 1.0,
    face_quality: Mapping[str, float] | None = None,
    faces: Mapping[str, FaceVisibility] | None = None,
) -> tuple[np.ndarray, dict[str, FaceVisibility]]:
    """Fast mathematically identical Schur-complement Fisher matrix using pre-projected corners."""
    if faces is None:
        faces_dict = inspect_all_faces_from_corners(
            box, cam, corners_3d, corners_left, corners_right, corners_z, center_mm=ws.center_mm
        )
    else:
        faces_dict = dict(faces)

    q_view = float(view_quality)
    if q_view < 0.0:
        q_view = 0.0
    elif q_view > 1.0:
        q_view = 1.0
    if q_view <= 1e-6:
        return np.zeros((6, 6), dtype=np.float64), faces_dict

    fq_map = face_quality if face_quality is not None else {}

    jt_rows: list[np.ndarray] = []
    jp_rows: list[np.ndarray] = []
    w_rows: list[np.ndarray] = []

    # 1. Monocular 2D perpendicular edge constraints using pre-projected 8 corners
    a_ids, b_ids, ew_list = _unique_visible_edge_ids(faces_dict, fq_map)
    if a_ids:
        a_arr = np.array(a_ids, dtype=np.intp)
        b_arr = np.array(b_ids, dtype=np.intp)
        ew_arr = np.array(ew_list, dtype=np.float64)

        # Compute 8 corner Jacobians ONCE per view
        jt_8, jp_8 = _corner_jacobians_3d(box.axes, ws.corner_rho_skew)
        z_safe = np.maximum(corners_z, 1e-3)
        inv_z = 1.0 / z_safe
        inv_z2 = inv_z * inv_z

        jl_8 = np.zeros((8, 2, 3), dtype=np.float64)
        jl_8[:, 0, 0] = cam.fx * inv_z
        jl_8[:, 0, 2] = -cam.fx * corners_3d[:, 0] * inv_z2
        jl_8[:, 1, 1] = cam.fy * inv_z
        jl_8[:, 1, 2] = -cam.fy * corners_3d[:, 1] * inv_z2

        jr_8 = jl_8.copy()
        jr_8[:, 0, 2] = -cam.fx * (corners_3d[:, 0] - cam.baseline_mm) * inv_z2

        # Pre-multiply projection * point Jacobians for the 8 corners: (8, 2, 6)
        # Note: (2, 3) @ (3, 6) -> (2, 6) for only 8 corners instead of 36 edge endpoints!
        jl_t8 = np.matmul(jl_8, jt_8)
        jl_p8 = np.matmul(jl_8, jp_8)
        jr_t8 = np.matmul(jr_8, jt_8)
        jr_p8 = np.matmul(jr_8, jp_8)

        z_ok = (corners_z[a_arr] > cam.z_min_mm) & (corners_z[b_arr] > cam.z_min_mm)
        for uv_8, j_t8, j_p8 in (
            (corners_left, jl_t8, jl_p8),
            (corners_right, jr_t8, jr_p8),
        ):
            dv = uv_8[b_arr] - uv_8[a_arr]
            px_len = np.sqrt(dv[:, 0] * dv[:, 0] + dv[:, 1] * dv[:, 1])
            ok = z_ok & (px_len >= 4.0)
            if not np.any(ok):
                continue
            idx = np.flatnonzero(ok)
            inv_l = 1.0 / px_len[idx]
            n2d_0 = -dv[idx, 1] * inv_l
            n2d_1 = dv[idx, 0] * inv_l
            len_gain = np.clip(px_len[idx] / 28.0, 0.15, 2.5)
            w_end = 0.5 * q_view * ew_arr[idx] * len_gain * ws.inv_var_edge_base

            for end_ids in (a_arr[idx], b_arr[idx]):
                jt_rows.append(n2d_0[:, None] * j_t8[end_ids, 0, :] + n2d_1[:, None] * j_t8[end_ids, 1, :])
                jp_rows.append(n2d_0[:, None] * j_p8[end_ids, 0, :] + n2d_1[:, None] * j_p8[end_ids, 1, :])
                w_rows.append(w_end)

    # 2. Binocular interior face disparity constraints (plane-normal stereo depth)
    for name in FACE_NAMES:
        fv = faces_dict[name]
        if not fv.visible_binocular or fv.valid_px <= 0 or fv.sample_local_coords.shape[0] == 0:
            continue
        fq = float(fq_map.get(name, 1.0)) if fq_map else 1.0
        if fq <= 0.0:
            continue

        n_patches = min(cfg.max_patches_per_face, float(fv.valid_px) / max(1.0, ws.win_area))
        min_span = fv.span_u if fv.span_u < fv.span_v else fv.span_v
        span_factor = min_span / 0.25
        if span_factor < 0.15:
            span_factor = 0.15
        elif span_factor > 1.0:
            span_factor = 1.0
        n_eff = (n_patches if n_patches > 0.25 else 0.25) * span_factor

        grad_var = (cfg.slant_noise_gain * fv.window_disp_spread_px) ** 2
        sigma_d_eff2 = cfg.sigma_disp_px * cfg.sigma_disp_px + grad_var
        w_per_sample = (q_view * fq * n_eff) / (fv.sample_local_coords.shape[0] * sigma_d_eff2)

        pts_s = local_to_world(box, fv.sample_local_coords)
        normal = fv.normal
        z_s = pts_s[:, 2]
        n_dot_x = pts_s @ normal
        ok = (z_s > cam.z_min_mm) & (n_dot_x < -1e-3)
        if not np.any(ok):
            continue
        locs_ok = fv.sample_local_coords[ok]
        coeff = -(cam.fx * cam.baseline_mm) / (z_s[ok] * n_dot_x[ok])
        jt_s, jp_s = _batch_point_jacobians_3d(box, locs_ok)
        # normal @ jt_s -> (M, 6)
        n_jt = (normal[0] * jt_s[:, 0, :] + normal[1] * jt_s[:, 1, :] + normal[2] * jt_s[:, 2, :]) * coeff[:, None]
        n_jp = (normal[0] * jp_s[:, 0, :] + normal[1] * jp_s[:, 1, :] + normal[2] * jp_s[:, 2, :]) * coeff[:, None]
        jt_rows.append(n_jt)
        jp_rows.append(n_jp)
        w_rows.append(np.full(locs_ok.shape[0], w_per_sample, dtype=np.float64))

    if not jt_rows:
        return np.zeros((6, 6), dtype=np.float64), faces_dict

    Jt = np.vstack(jt_rows)
    Jp = np.vstack(jp_rows)
    W = np.concatenate(w_rows)
    wJt = W[:, None] * Jt
    H_tt = wJt.T @ Jt
    H_tp = wJt.T @ Jp
    H_pp = (W[:, None] * Jp).T @ Jp

    B = 0.5 * (H_pp + H_pp.T) + ws.lambda_p
    sol = np.linalg.solve(B, H_tp.T)
    I_eff = H_tt - H_tp @ sol
    I_eff = 0.5 * (I_eff + I_eff.T)

    eigvals, eigvecs = np.linalg.eigh(I_eff)
    if float(eigvals[0]) < 0.0:
        eigvals = np.maximum(eigvals, 0.0)
        I_eff = (eigvecs * eigvals[None, :]) @ eigvecs.T
        I_eff = 0.5 * (I_eff + I_eff.T)

    return I_eff, faces_dict


def view_effective_information_batch(
    box: BoxModel,
    cam: CameraModel,
    cfg: PlannerConfig,
    ws: ProposalWorkspace,
    rot_axes: np.ndarray,
    rot_c3: np.ndarray,
    rot_l: np.ndarray,
    rot_r: np.ndarray,
    rot_z: np.ndarray,
) -> tuple[np.ndarray, BatchedFaces]:
    """Fully angle-batched Schur-complement Fisher information for M candidate angles.

    Computes (M, 6, 6) effective Fisher matrices and BatchedFaces in vectorized NumPy
    with zero Python loops over angles, mathematically identical to per-angle evaluation.
    """
    M = rot_axes.shape[0]
    bf = inspect_faces_batch(box, cam, rot_axes, rot_c3, rot_l, rot_r, rot_z, center_mm=ws.center_mm)

    # 1. Per-face edge weights (M, 3) -> scatter into fixed 12 cuboid edges (M, 12)
    inc_w = np.clip((bf.cos_incidence - 0.05) / 0.30, 0.0, 1.0)
    ap_w = np.clip((bf.aperture_px - 3.0) / 15.0, 0.0, 1.0)
    w_face = np.where(bf.visible, (0.25 + 0.75 * inc_w) * ap_w, 0.0)
    w_face = np.where(w_face > 1e-4, w_face, 0.0)  # (M, 3)

    # Scatter 3 face weights into (M, 3, 12) and combine branchlessly per edge
    edge_face_w = np.zeros((M, 3, 12), dtype=np.float64)
    # Face 0: long_wall (axis 1)
    pos0 = bf.sign[:, 0] >= 0.0
    e_pos1 = np.array(_FACE_EDGE_IDS[(1, True)], dtype=np.intp)
    e_neg1 = np.array(_FACE_EDGE_IDS[(1, False)], dtype=np.intp)
    e_idx0 = np.where(pos0[:, None], e_pos1[None, :], e_neg1[None, :])
    m_grid = np.arange(M, dtype=np.intp)[:, None]
    edge_face_w[m_grid, 0, e_idx0] = w_face[:, 0:1]

    # Face 1: narrow_wall (axis 0)
    pos1 = bf.sign[:, 1] >= 0.0
    e_pos0 = np.array(_FACE_EDGE_IDS[(0, True)], dtype=np.intp)
    e_neg0 = np.array(_FACE_EDGE_IDS[(0, False)], dtype=np.intp)
    e_idx1 = np.where(pos1[:, None], e_pos0[None, :], e_neg0[None, :])
    edge_face_w[m_grid, 1, e_idx1] = w_face[:, 1:2]

    # Face 2: top_face (axis 2)
    e_top = np.array(_FACE_EDGE_IDS[(2, True)], dtype=np.intp)
    edge_face_w[:, 2, e_top] = w_face[:, 2:3]

    # Each cuboid edge is touched by at most 2 of the 3 visible faces:
    # combine (w1, w2) -> min(1.35, max + 0.35 * min)
    sorted_efw = np.sort(edge_face_w, axis=1)  # (M, 3, 12); [:, 0, :] is always 0
    ew_12 = np.minimum(1.35, sorted_efw[:, 2, :] + 0.35 * sorted_efw[:, 1, :])  # (M, 12)

    # 2. Batch corner Jacobians for all M angles x 8 corners: (M, 8, 3, 6)
    E_batch = np.swapaxes(rot_axes, -1, -2)  # (M, 3, 3)
    jt_8 = np.zeros((M, 8, 3, 6), dtype=np.float64)
    jt_8[:, :, :, 0] = CORNER_LOCAL_XI[None, :, 0:1] * rot_axes[:, None, 0, :]
    jt_8[:, :, :, 1] = CORNER_LOCAL_XI[None, :, 1:2] * rot_axes[:, None, 1, :]
    jt_8[:, :, :, 2] = CORNER_LOCAL_XI[None, :, 2:3] * rot_axes[:, None, 2, :]
    jt_8[:, :, 0, 3] = 1.0
    jt_8[:, :, 1, 4] = 1.0
    jt_8[:, :, 2, 5] = 1.0

    jp_8 = np.empty((M, 8, 3, 6), dtype=np.float64)
    jp_8[:, :, :, 0:3] = E_batch[:, None, :, :]
    jp_8[:, :, :, 3:6] = -np.matmul(E_batch[:, None, :, :], ws.corner_rho_skew[None, :, :, :])

    # Projection Jacobians (M, 8, 2, 3) -> chain into (M, 8, 2, 6)
    z_safe = np.maximum(rot_z, 1e-3)
    inv_z = 1.0 / z_safe
    inv_z2 = inv_z * inv_z
    jl_8 = np.zeros((M, 8, 2, 3), dtype=np.float64)
    jl_8[:, :, 0, 0] = cam.fx * inv_z
    jl_8[:, :, 0, 2] = -cam.fx * rot_c3[:, :, 0] * inv_z2
    jl_8[:, :, 1, 1] = cam.fy * inv_z
    jl_8[:, :, 1, 2] = -cam.fy * rot_c3[:, :, 1] * inv_z2

    jr_8 = jl_8.copy()
    jr_8[:, :, 0, 2] = -cam.fx * (rot_c3[:, :, 0] - cam.baseline_mm) * inv_z2

    jl_t8 = np.matmul(jl_8, jt_8)  # (M, 8, 2, 6)
    jl_p8 = np.matmul(jl_8, jp_8)
    jr_t8 = np.matmul(jr_8, jt_8)
    jr_p8 = np.matmul(jr_8, jp_8)

    # Assemble all 48 edge rows (2 eyes x 2 endpoints x 12 edges) -> (M, 48, 6)
    z_ok_12 = (rot_z[:, CUBOID_EDGE_A] > cam.z_min_mm) & (rot_z[:, CUBOID_EDGE_B] > cam.z_min_mm)
    Jt_all = np.zeros((M, 75, 6), dtype=np.float64)
    Jp_all = np.zeros((M, 75, 6), dtype=np.float64)
    W_all = np.zeros((M, 75), dtype=np.float64)

    row_off = 0
    for uv_8, j_t8, j_p8 in ((rot_l, jl_t8, jl_p8), (rot_r, jr_t8, jr_p8)):
        dv = uv_8[:, CUBOID_EDGE_B, :] - uv_8[:, CUBOID_EDGE_A, :]  # (M, 12, 2)
        px_len = np.sqrt(dv[:, :, 0] * dv[:, :, 0] + dv[:, :, 1] * dv[:, :, 1])
        ok = z_ok_12 & (px_len >= 4.0) & (ew_12 > 0.0)
        safe_l = np.where(ok, px_len, 1.0)
        n0 = -dv[:, :, 1] / safe_l
        n1 = dv[:, :, 0] / safe_l
        len_gain = np.clip(px_len / 28.0, 0.15, 2.5)
        w_e = np.where(ok, 0.5 * ew_12 * len_gain * ws.inv_var_edge_base, 0.0)

        for end_ids in (CUBOID_EDGE_A, CUBOID_EDGE_B):
            Jt_all[:, row_off : row_off + 12, :] = (
                n0[:, :, None] * j_t8[:, end_ids, 0, :] + n1[:, :, None] * j_t8[:, end_ids, 1, :]
            )
            Jp_all[:, row_off : row_off + 12, :] = (
                n0[:, :, None] * j_p8[:, end_ids, 0, :] + n1[:, :, None] * j_p8[:, end_ids, 1, :]
            )
            W_all[:, row_off : row_off + 12] = w_e
            row_off += 12

    # 3. Batch all 27 interior disparity slots (3 faces x 9 samples) -> rows 48..74
    # Per-face weight per valid sample: (M, 3)
    n_patches = np.minimum(cfg.max_patches_per_face, bf.valid_px.astype(np.float64) / max(1.0, ws.win_area))
    span_factor = np.clip(np.minimum(bf.span_u, bf.span_v) / 0.25, 0.15, 1.0)
    n_eff = np.maximum(0.25, n_patches) * span_factor
    sigma_d_eff2 = cfg.sigma_disp_px * cfg.sigma_disp_px + (cfg.slant_noise_gain * bf.window_disp_spread_px) ** 2
    has_disp = bf.visible & (bf.valid_px > 0) & (bf.sample_counts > 0)
    safe_cnt = np.where(has_disp, bf.sample_counts.astype(np.float64), 1.0)
    w_face_s = np.where(has_disp, n_eff / (safe_cnt * sigma_d_eff2), 0.0)  # (M, 3)

    slot_mask = np.arange(9, dtype=np.int64)[None, None, :] < bf.sample_counts[:, :, None]  # (M, 3, 9)
    # Reshape (M, 3, 9, ...) -> (M, 27, ...)
    sloc_27 = bf.sample_local_coords.reshape(M, 27, 3)
    snorm_27 = np.repeat(bf.normal, 9, axis=1)  # (M, 27, 3)
    sw_27 = np.where(slot_mask, w_face_s[:, :, None], 0.0).reshape(M, 27)

    # World positions of sample points: bc + (sloc * dims) @ rot_axes
    rho_27 = sloc_27 * ws.dims_mm[None, None, :]  # (M, 27, 3)
    pts_27 = box.bottom_center_mm[None, None, :] + np.matmul(rho_27, rot_axes)  # (M, 27, 3)
    z_27 = pts_27[:, :, 2]
    n_dot_x_27 = np.sum(pts_27 * snorm_27, axis=-1)
    ok_27 = (sw_27 > 0.0) & (z_27 > cam.z_min_mm) & (n_dot_x_27 < -1e-3)
    denom_27 = np.where(ok_27, z_27 * n_dot_x_27, -1.0)
    coeff_27 = np.where(ok_27, -(cam.fx * cam.baseline_mm) / denom_27, 0.0)

    # n_f @ dX/dtheta and n_f @ dX/dp_k directly without allocating full (M, 27, 3, 6) tensors!
    # dX/dtheta = [xi0*e0, xi1*e1, xi2*e2, I_3] -> n @ dX/dtheta:
    n_dot_e = np.matmul(snorm_27, E_batch)  # (M, 27, 3), components [n.e0, n.e1, n.e2]
    n_jt_27 = np.empty((M, 27, 6), dtype=np.float64)
    n_jt_27[:, :, 0:3] = sloc_27 * n_dot_e
    n_jt_27[:, :, 3:6] = snorm_27

    # dX/dp_k = [E, -E [rho]_x] -> n @ dX/dp_k = [n_dot_e, -(n_dot_e) [rho]_x]
    # Note: -(a^T [rho]_x) = (rho x a)^T! Check: (a^T [rho]_x)_j = (a x rho)_j?
    # Let's check: [rho]_x w = rho x w, so a . (rho x w) = (a x rho) . w, hence -(a . (rho x w)) = (rho x a) . w!
    n_jp_27 = np.empty((M, 27, 6), dtype=np.float64)
    n_jp_27[:, :, 0:3] = n_dot_e
    n_jp_27[:, :, 3] = rho_27[:, :, 1] * n_dot_e[:, :, 2] - rho_27[:, :, 2] * n_dot_e[:, :, 1]
    n_jp_27[:, :, 4] = rho_27[:, :, 2] * n_dot_e[:, :, 0] - rho_27[:, :, 0] * n_dot_e[:, :, 2]
    n_jp_27[:, :, 5] = rho_27[:, :, 0] * n_dot_e[:, :, 1] - rho_27[:, :, 1] * n_dot_e[:, :, 0]

    Jt_all[:, 48:75, :] = coeff_27[:, :, None] * n_jt_27
    Jp_all[:, 48:75, :] = coeff_27[:, :, None] * n_jp_27
    W_all[:, 48:75] = np.where(ok_27, sw_27, 0.0)

    # 4. Batched Hessian assembly & Schur complement across all M angles in ONE BLAS/LAPACK pass
    wJt = W_all[:, :, None] * Jt_all
    wJp = W_all[:, :, None] * Jp_all
    H_tt = np.matmul(np.swapaxes(wJt, -1, -2), Jt_all)  # (M, 6, 6)
    H_tp = np.matmul(np.swapaxes(wJt, -1, -2), Jp_all)  # (M, 6, 6)
    H_pp = np.matmul(np.swapaxes(wJp, -1, -2), Jp_all)  # (M, 6, 6)

    B = 0.5 * (H_pp + np.swapaxes(H_pp, -1, -2)) + ws.lambda_p[None, :, :]
    sol = np.linalg.solve(B, np.swapaxes(H_tp, -1, -2))
    I_eff = H_tt - np.matmul(H_tp, sol)
    I_eff = 0.5 * (I_eff + np.swapaxes(I_eff, -1, -2))

    # Batched PSD hygiene clip
    eigvals, eigvecs = np.linalg.eigh(I_eff)
    neg_any = eigvals[:, 0] < 0.0
    if np.any(neg_any):
        ev_c = np.maximum(eigvals[neg_any], 0.0)
        v_c = eigvecs[neg_any]
        rec = np.matmul(v_c * ev_c[:, None, :], np.swapaxes(v_c, -1, -2))
        I_eff[neg_any] = 0.5 * (rec + np.swapaxes(rec, -1, -2))

    return I_eff, bf


def view_effective_information(
    box: BoxModel,
    cam: CameraModel,
    cfg: PlannerConfig,
    *,
    view_quality: float = 1.0,
    face_quality: Mapping[str, float] | None = None,
    faces: Mapping[str, FaceVisibility] | None = None,
) -> tuple[np.ndarray, dict[str, FaceVisibility]]:
    """Compute Schur-complement effective 6x6 Fisher information on theta for one view."""
    ws = build_proposal_workspace(box, cam, cfg)
    corners_3d = box.corners_3d()
    corners_left, corners_right, _, corners_z = project_stereo(corners_3d, cam)
    return view_effective_information_fast(
        box,
        cam,
        cfg,
        ws,
        corners_3d,
        corners_left,
        corners_right,
        corners_z,
        view_quality=view_quality,
        face_quality=face_quality,
        faces=faces,
    )


def weak_prior_information(box: BoxModel, cam: CameraModel, cfg: PlannerConfig) -> np.ndarray:
    """Weak physical prior on theta so unobserved dimensions stay finite."""
    L, W, H = box.dims_mm
    dist = float(np.linalg.norm(box.center_mm - cam.midpoint_mm))
    rel = max(0.05, float(cfg.regularization_rel))
    stds = np.array(
        [
            rel * L,
            rel * W,
            rel * H,
            rel * max(dist, 200.0),
            rel * max(dist, 200.0),
            rel * max(dist, 200.0),
        ],
        dtype=np.float64,
    )
    return np.diag(1.0 / (stds * stds))


def _summary_from_sigma(
    sigma: np.ndarray,
    ws: ProposalWorkspace,
    cfg: PlannerConfig,
) -> ObservabilitySummary:
    rel_L = float(np.sqrt(max(0.0, float(sigma[0, 0])))) / ws.L
    rel_W = float(np.sqrt(max(0.0, float(sigma[1, 1])))) / ws.W
    rel_H = float(np.sqrt(max(0.0, float(sigma[2, 2])))) / ws.H
    rel_D = float(np.sqrt(max(0.0, float(ws.g_D @ sigma @ ws.g_D)))) / ws.dist_mm
    rel_V = float(np.sqrt(max(0.0, float(ws.g_V @ sigma @ ws.g_V))))

    worst = max(rel_L, rel_W, rel_H, rel_D)
    rms = float(np.sqrt(0.25 * (rel_L * rel_L + rel_W * rel_W + rel_H * rel_H + rel_D * rel_D)))
    composite = cfg.weight_rms * rms + cfg.weight_worst * worst + cfg.weight_volume * (rel_V / 3.0)

    named = [
        ("long_edge", rel_L),
        ("narrow_edge", rel_W),
        ("height", rel_H),
        ("center_distance", rel_D),
    ]
    named.sort(key=lambda item: item[1], reverse=True)
    thresh = 0.80 * worst
    limiting = tuple(name for name, val in named if val >= thresh)

    return ObservabilitySummary(
        rel_std_L=rel_L,
        rel_std_W=rel_W,
        rel_std_H=rel_H,
        rel_std_D=rel_D,
        rel_std_V=rel_V,
        worst_rel_std=worst,
        rms_rel_std=rms,
        composite_risk=float(composite),
        limiting_factors=limiting,
    )


def summarize_information_batch(
    info_stack: np.ndarray,
    ws: ProposalWorkspace,
    cfg: PlannerConfig,
) -> list[ObservabilitySummary]:
    """Invert a batch of (M, 6, 6) Fisher matrices in one vectorized call."""
    I_reg = info_stack + ws.prior_info[None, :, :]
    I_reg = 0.5 * (I_reg + np.swapaxes(I_reg, -1, -2))
    sigmas = np.linalg.inv(I_reg)
    sigmas = 0.5 * (sigmas + np.swapaxes(sigmas, -1, -2))
    return [_summary_from_sigma(sigmas[m], ws, cfg) for m in range(sigmas.shape[0])]


def summarize_information(
    info_total: np.ndarray,
    box: BoxModel,
    cam: CameraModel,
    cfg: PlannerConfig,
    *,
    ws: ProposalWorkspace | None = None,
) -> ObservabilitySummary:
    """Invert total Fisher information and extract relative uncertainties for L, W, H, D, V."""
    if ws is None:
        ws = build_proposal_workspace(box, cam, cfg)
    I_reg = info_total + ws.prior_info
    I_reg = 0.5 * (I_reg + I_reg.T)
    sigma = np.linalg.inv(I_reg)
    sigma = 0.5 * (sigma + sigma.T)
    return _summary_from_sigma(sigma, ws, cfg)
