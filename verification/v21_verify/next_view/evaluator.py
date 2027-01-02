"""Independent synthetic stereo simulator & posterior geometry evaluator.

STRICT ISOLATION & METHOD BOUNDARIES
------------------------------------
1. Scoring isolation: This module NEVER imports `observability.py` or reuses
   V21's Fisher scoring formula. It evaluates policies via an independent
   multi-view damped Gauss-Newton (LM) nonlinear least-squares solver plus
   direct physical stereo safety and interior wall-support checks.
2. Zero ground-truth init leakage: View-0's observed candidate model
   (obs_dims, obs_bc, obs_yaw) and subsequent pose updates are fitted ONLY from
   View-0 / View-k's own simulated noisy stereo observations (starting from a
   measurement-derived coarse depth/projection guess), NEVER by perturbing
   ground-truth dimensions or ground-truth actual turn deltas.
3. Explicit simulation boundaries (cannot be extrapolated as real-board gains):
   - Edge and face correspondence (which box edge/face each simulated residual
     belongs to) is provided by the synthetic mask rather than detected from
     raw grayscale images + FPGA Q6 ZNCC matching.
   - Noise follows a parametric Gaussian + Q6 quantization + linear disparity
     gradient model (plus optional systematic bias / face occlusion), omitting
     real textureless reflections, lens distortion residuals, and stereo
     cost-volume multi-modal false matches.
"""

from __future__ import annotations

import ctypes
from dataclasses import dataclass
from pathlib import Path
import sys
from typing import Any, Callable
import numpy as np

_HOST_PC = Path(__file__).resolve().parents[3] / "software" / "host_pc"
if str(_HOST_PC) not in sys.path:
    sys.path.insert(0, str(_HOST_PC))

from geometry_v11.v21.next_view import propose as v21_propose  # noqa: E402


# ---------------------------------------------------------------------------
# Process Peak RSS helper (Windows + POSIX fallback)
# ---------------------------------------------------------------------------

def get_peak_rss_mib() -> float:
    """Return current process peak working set / RSS in MiB."""
    if sys.platform == "win32":
        class _PROCESS_MEMORY_COUNTERS(ctypes.Structure):
            _fields_ = [
                ("cb", ctypes.c_ulong),
                ("PageFaultCount", ctypes.c_ulong),
                ("PeakWorkingSetSize", ctypes.c_size_t),
                ("WorkingSetSize", ctypes.c_size_t),
                ("QuotaPeakPagedPoolUsage", ctypes.c_size_t),
                ("QuotaPagedPoolUsage", ctypes.c_size_t),
                ("QuotaPeakNonPagedPoolUsage", ctypes.c_size_t),
                ("QuotaNonPagedPoolUsage", ctypes.c_size_t),
                ("PagefileUsage", ctypes.c_size_t),
                ("PeakPagefileUsage", ctypes.c_size_t),
            ]

        pmc = _PROCESS_MEMORY_COUNTERS()
        pmc.cb = ctypes.sizeof(pmc)
        kernel32 = ctypes.windll.kernel32
        psapi = ctypes.windll.psapi
        kernel32.GetCurrentProcess.restype = ctypes.c_void_p
        psapi.GetProcessMemoryInfo.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_ulong]
        psapi.GetProcessMemoryInfo.restype = ctypes.c_int
        hproc = kernel32.GetCurrentProcess()
        ok = psapi.GetProcessMemoryInfo(hproc, ctypes.byref(pmc), pmc.cb)
        if ok:
            return float(pmc.PeakWorkingSetSize) / (1024.0 * 1024.0)
        return 0.0
    import resource
    ru = resource.getrusage(resource.RUSAGE_SELF)
    return float(ru.ru_maxrss) / 1024.0


# ---------------------------------------------------------------------------
# Independent ground-truth geometry helpers (self-contained inside verifier)
# ---------------------------------------------------------------------------

def tilted_up_axis(pitch_deg: float) -> np.ndarray:
    """Camera looks downward by pitch_deg -> world up in camera frame is (0, -cos, -sin)."""
    r = np.deg2rad(float(pitch_deg))
    return np.array([0.0, -np.cos(r), -np.sin(r)], dtype=np.float64)


def make_upright_axes(up_axis: np.ndarray, yaw_deg: float, roll_deg: float = 0.0, tilt_deg: float = 0.0) -> np.ndarray:
    """Construct right-handed rows [eL, eW, eH] from up_axis, yaw, and optional small tilt."""
    u = np.asarray(up_axis, dtype=np.float64)
    u = u / np.linalg.norm(u)
    ref = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    e0 = ref - np.dot(ref, u) * u
    e0 = e0 / np.linalg.norm(e0)
    e1 = np.cross(u, e0)
    e1 = e1 / np.linalg.norm(e1)

    yr = np.deg2rad(float(yaw_deg))
    cy, sy = np.cos(yr), np.sin(yr)
    eL = cy * e0 + sy * np.cross(u, e0)
    eW = cy * e1 + sy * np.cross(u, e1)
    axes = np.vstack((eL, eW, u))

    if abs(roll_deg) > 1e-9 or abs(tilt_deg) > 1e-9:
        rx = np.deg2rad(float(roll_deg))
        ry = np.deg2rad(float(tilt_deg))
        rot_local = np.array(
            [
                [np.cos(ry), np.sin(ry) * np.sin(rx), np.sin(ry) * np.cos(rx)],
                [0.0, np.cos(rx), -np.sin(rx)],
                [-np.sin(ry), np.cos(ry) * np.sin(rx), np.cos(ry) * np.cos(rx)],
            ],
            dtype=np.float64,
        )
        axes = rot_local @ axes
    return axes


def box_corners(bottom_center: np.ndarray, dims: np.ndarray, axes: np.ndarray) -> np.ndarray:
    L, W, H = dims
    eL, eW, eH = axes
    pts = np.empty((8, 3), dtype=np.float64)
    for idx in range(8):
        sL = 0.5 if (idx & 4) else -0.5
        sW = 0.5 if (idx & 2) else -0.5
        sH = 1.0 if (idx & 1) else 0.0
        pts[idx] = bottom_center + (sL * L) * eL + (sW * W) * eW + (sH * H) * eH
    return pts


def proj_stereo(pts: np.ndarray, cam: dict[str, Any]) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    z = pts[..., 2]
    zs = np.where(z > 1e-3, z, 1e-3)
    ul = cam["fx"] * pts[..., 0] / zs + cam["cx"]
    vl = cam["fy"] * pts[..., 1] / zs + cam["cy"]
    d = cam["fx"] * cam["baseline_mm"] / zs + cam.get("d_cx", 0.0)
    ur = ul - d
    return np.stack((ul, vl), axis=-1), np.stack((ur, vl), axis=-1), d, z


def corners_safe(corners: np.ndarray, cam: dict[str, Any]) -> bool:
    left, right, disp, z = proj_stereo(corners, cam)
    b = cam.get("border_px", 8.0)
    w, h = cam.get("width", 640), cam.get("height", 480)
    d_min, d_max = cam.get("disp_min", 1.0), cam.get("disp_max", 94.0)
    return bool(
        np.all(z > 80.0)
        and np.all((disp > d_min) & (disp < d_max))
        and np.all((left[:, 0] >= b) & (left[:, 0] <= w - b) & (left[:, 1] >= b) & (left[:, 1] <= h - b))
        and np.all((right[:, 0] >= b) & (right[:, 0] <= w - b))
    )


def _point_in_inset_quad(pts_xy: np.ndarray, quad: np.ndarray, pad_x: float, pad_y: float) -> np.ndarray:
    edges = np.roll(quad, -1, axis=0) - quad
    n = np.column_stack((-edges[:, 1], edges[:, 0]))
    lengths = np.linalg.norm(n, axis=1)
    if float(lengths.min()) <= 1e-5:
        return np.zeros(len(pts_xy), dtype=bool)
    n = n / lengths[:, None]
    centroid = quad.mean(axis=0)
    signs = np.sign(((centroid[None, :] - quad) * n).sum(axis=1))
    if abs(float(signs.sum())) < 3.5:
        return np.zeros(len(pts_xy), dtype=bool)
    n = n * signs[:, None]
    offset = -(quad * n).sum(axis=1) - np.abs(n) @ np.array([pad_x, pad_y], dtype=np.float64)
    vals = pts_xy @ n.T + offset[None, :]
    return np.all(vals > 0.0, axis=1)


def _quad_aperture(quad: np.ndarray) -> float:
    ab = np.roll(quad, -1, axis=0) - quad
    ac = np.roll(quad, 1, axis=0) - quad
    area = np.abs(ab[:, 0] * ac[:, 1] - ab[:, 1] * ac[:, 0])
    denom = np.maximum(1e-8, np.maximum(np.linalg.norm(ab, axis=1), np.linalg.norm(ac, axis=1)))
    return float(np.min(area / denom))


@dataclass(frozen=True)
class SyntheticScene:
    name: str
    category: str
    description: str
    camera: dict[str, Any]
    true_dims_mm: tuple[float, float, float]  # (L, W, H)
    true_bottom_center_mm: tuple[float, float, float]
    pitch_deg: float
    initial_yaw_deg: float
    # Realistic execution / noise settings
    sigma_edge_px: float = 0.9
    sigma_disp_px: float = 0.25
    disp_bias_px: float = 0.0
    actual_yaw_error_deg: float = 0.0
    yaw_error_random_std_deg: float = 1.5
    pivot_slip_std_mm: float = 6.0
    pivot_slip_fixed_mm: tuple[float, float] = (0.0, 0.0)
    tilt_jitter_std_deg: float = 0.5
    # Optional upstream detector distortion (applied on top of View-0 observed fit)
    init_dim_rel_bias: tuple[float, float, float] = (0.0, 0.0, 0.0)
    init_yaw_bias_deg: float = 0.0
    # Unmodeled scene pathologies (for honest counterexamples)
    occluded_faces: tuple[str, ...] = ()
    expect_reposition: bool = False
    max_turns: int = 2


@dataclass
class SimulatedViewObs:
    """Noisy synthetic stereo observations captured at one true physical pose."""

    true_yaw_deg: float
    true_bottom_center: np.ndarray
    true_axes: np.ndarray
    safe_in_frame: bool
    # 2D edge observations: (local_a, local_b, eye_idx, n2d, meas_sa, meas_sb, sigma)
    edge_obs: list[tuple[np.ndarray, np.ndarray, int, np.ndarray, float, float, float]]
    # Interior disparity observations: (local_xi, u_l, v_l, meas_disp, sigma_d, face_name)
    disp_obs: list[tuple[np.ndarray, float, float, float, float, str]]
    # Observed noisy 2D left bounding box of visible unclipped edges (for measurement-only init)
    obs_left_uv_pts: np.ndarray
    # Physical wall coverage summary
    wall_valid_patches: dict[str, int]
    wall_apertures_px: dict[str, float]


def simulate_stereo_observation(
    scene: SyntheticScene,
    true_bc: np.ndarray,
    true_axes: np.ndarray,
    true_yaw_deg: float,
    rng: np.random.Generator,
) -> SimulatedViewObs:
    """Generate synthetic noisy 2D edge & Q6-quantized binocular disparity data."""
    cam = scene.camera
    dims = np.asarray(scene.true_dims_mm, dtype=np.float64)
    corners = box_corners(true_bc, dims, true_axes)
    is_safe = corners_safe(corners, cam)

    mid = np.array([0.5 * cam["baseline_mm"], 0.0, 0.0], dtype=np.float64)
    center = true_bc + 0.5 * dims[2] * true_axes[2]
    w_img, h_img = float(cam.get("width", 640)), float(cam.get("height", 480))
    b_px = float(cam.get("border_px", 8.0))
    d_min, d_max = float(cam.get("disp_min", 1.0)), float(cam.get("disp_max", 94.0))

    face_defs = (("long_wall", 1), ("narrow_wall", 0), ("top_face", 2))
    edge_map: dict[tuple[tuple[float, ...], tuple[float, ...]], tuple[np.ndarray, np.ndarray, float]] = {}
    disp_obs: list[tuple[np.ndarray, float, float, float, float, str]] = []
    wall_valid_patches = {"long_wall": 0, "narrow_wall": 0, "top_face": 0}
    wall_apertures = {"long_wall": 0.0, "narrow_wall": 0.0, "top_face": 0.0}

    for fname, axis_idx in face_defs:
        if axis_idx == 2:
            sign = 1.0
            normal = true_axes[2]
            plane_p = float(np.dot(normal, center) + 0.5 * dims[2])
            quad_loc = np.array([[-0.5, -0.5, 1.0], [0.5, -0.5, 1.0], [0.5, 0.5, 1.0], [-0.5, 0.5, 1.0]])
        else:
            n0 = true_axes[axis_idx]
            sign = 1.0 if float(np.dot(n0, mid - center)) >= 0.0 else -1.0
            normal = sign * n0
            plane_p = float(np.dot(normal, center) + 0.5 * dims[axis_idx])
            if axis_idx == 1:
                quad_loc = np.array(
                    [[-0.5, 0.5 * sign, 0.0], [0.5, 0.5 * sign, 0.0],
                     [0.5, 0.5 * sign, 1.0], [-0.5, 0.5 * sign, 1.0]]
                )
            else:
                quad_loc = np.array(
                    [[0.5 * sign, -0.5, 0.0], [0.5 * sign, 0.5, 0.0],
                     [0.5 * sign, 0.5, 1.0], [0.5 * sign, -0.5, 1.0]]
                )

        if plane_p >= -1e-2 or plane_p >= cam["baseline_mm"] * normal[0] - 1e-2:
            continue

        quad_3d = true_bc + (quad_loc * dims) @ true_axes
        ql, qr, _, qz = proj_stereo(quad_3d, cam)
        if float(np.min(qz)) <= 80.0:
            continue

        ap = min(_quad_aperture(ql), _quad_aperture(qr))
        wall_apertures[fname] = ap
        if ap < 3.0:
            continue

        edge_sigma_mult = 2.5 if fname in scene.occluded_faces else 1.0
        for i in range(4):
            a = quad_loc[i]
            b = quad_loc[(i + 1) % 4]
            ka, kb = tuple(np.round(a, 4)), tuple(np.round(b, 4))
            key = (ka, kb) if ka < kb else (kb, ka)
            if key not in edge_map or edge_sigma_mult < edge_map[key][2]:
                edge_map[key] = (a, b, edge_sigma_mult)

        if fname in scene.occluded_faces:
            continue

        grid = np.linspace(-0.42, 0.42, 7)
        uu, vv = np.meshgrid(grid, grid)
        uu, vv = uu.ravel(), vv.ravel()
        locs = np.empty((uu.size, 3), dtype=np.float64)
        if axis_idx == 1:
            locs[:, 0] = uu
            locs[:, 1] = 0.5 * sign
            locs[:, 2] = 0.5 + vv
        elif axis_idx == 0:
            locs[:, 0] = 0.5 * sign
            locs[:, 1] = uu
            locs[:, 2] = 0.5 + vv
        else:
            locs[:, 0] = uu
            locs[:, 1] = vv
            locs[:, 2] = 1.0

        pts_s = true_bc + (locs * dims) @ true_axes
        sl, sr, sd, sz = proj_stereo(pts_s, cam)
        in_l = _point_in_inset_quad(sl, ql, 6.5, 5.5)
        in_r = _point_in_inset_quad(sr, qr, 7.0, 5.5)
        in_img = (
            (sz > 80.0)
            & (sd > d_min)
            & (sd < d_max)
            & (sl[:, 0] >= b_px)
            & (sl[:, 0] <= w_img - b_px)
            & (sl[:, 1] >= b_px)
            & (sl[:, 1] <= h_img - b_px)
            & (sr[:, 0] >= b_px)
            & (sr[:, 0] <= w_img - b_px)
        )
        ok = in_l & in_r & in_img
        n_ok = int(np.sum(ok))
        wall_valid_patches[fname] = n_ok
        if n_ok == 0:
            continue

        scale = cam["fx"] * cam["baseline_mm"] / plane_p
        du = scale * (normal[0] / cam["fx"])
        dv = scale * (normal[1] / cam["fy"])
        win_spread = abs(du) * 6.5 + abs(dv) * 5.5
        sigma_d = float(np.sqrt(scene.sigma_disp_px ** 2 + (0.35 * win_spread) ** 2))

        valid_idxs = np.flatnonzero(ok)
        if valid_idxs.size > 16:
            valid_idxs = valid_idxs[np.linspace(0, valid_idxs.size - 1, 16).round().astype(int)]
        for idx in valid_idxs:
            raw_d = float(sd[idx]) + scene.disp_bias_px + float(rng.normal(0.0, sigma_d))
            q6_d = round(raw_d * 64.0) / 64.0
            disp_obs.append((locs[idx].copy(), float(sl[idx, 0]), float(sl[idx, 1]), q6_d, sigma_d, fname))

    edge_obs: list[tuple[np.ndarray, np.ndarray, int, np.ndarray, float, float, float]] = []
    left_uv_samples: list[np.ndarray] = []
    for a_loc, b_loc, smult in edge_map.values():
        pts = true_bc + (np.vstack((a_loc, b_loc)) * dims) @ true_axes
        el, er, _, ez = proj_stereo(pts, cam)
        if float(np.min(ez)) <= 80.0:
            continue
        for eye_idx, uv in ((0, el), (1, er)):
            if (
                float(np.min(uv[:, 0])) < 2.0
                or float(np.max(uv[:, 0])) > w_img - 2.0
                or float(np.min(uv[:, 1])) < 2.0
                or float(np.max(uv[:, 1])) > h_img - 2.0
            ):
                continue
            dv = uv[1] - uv[0]
            px_len = float(np.linalg.norm(dv))
            if px_len < 5.0:
                continue
            n2d = np.array([-dv[1], dv[0]], dtype=np.float64) / px_len
            sig = scene.sigma_edge_px * smult / float(np.sqrt(np.clip(px_len / 28.0, 0.25, 2.2)))
            sa = float(np.dot(n2d, uv[0]) + rng.normal(0.0, sig))
            sb = float(np.dot(n2d, uv[1]) + rng.normal(0.0, sig))
            edge_obs.append((a_loc.copy(), b_loc.copy(), eye_idx, n2d, sa, sb, sig))
            if eye_idx == 0:
                left_uv_samples.append(uv[0] + rng.normal(0.0, sig, size=2))
                left_uv_samples.append(uv[1] + rng.normal(0.0, sig, size=2))

    obs_uv_arr = np.asarray(left_uv_samples, dtype=np.float64) if left_uv_samples else np.zeros((0, 2), dtype=np.float64)
    return SimulatedViewObs(
        true_yaw_deg=true_yaw_deg,
        true_bottom_center=true_bc.copy(),
        true_axes=true_axes.copy(),
        safe_in_frame=is_safe,
        edge_obs=edge_obs,
        disp_obs=disp_obs,
        obs_left_uv_pts=obs_uv_arr,
        wall_valid_patches=wall_valid_patches,
        wall_apertures_px=wall_apertures,
    )


# ---------------------------------------------------------------------------
# Independent Multi-View Nonlinear Least-Squares Posterior Geometry Estimator
# ---------------------------------------------------------------------------

def _pack_views_for_ba(views: list[SimulatedViewObs], cam: dict[str, Any]) -> list[dict[str, np.ndarray]]:
    fx, fy, cx, cy = cam["fx"], cam["fy"], cam["cx"], cam["cy"]
    face_to_id = {"long_wall": 0, "narrow_wall": 1, "top_face": 2}
    packed: list[dict[str, np.ndarray]] = []
    for vw in views:
        if vw.edge_obs:
            ea = np.array([e[0] for e in vw.edge_obs], dtype=np.float64)
            eb = np.array([e[1] for e in vw.edge_obs], dtype=np.float64)
            ee = np.array([e[2] for e in vw.edge_obs], dtype=np.int64)
            en = np.array([e[3] for e in vw.edge_obs], dtype=np.float64)
            esa = np.array([e[4] for e in vw.edge_obs], dtype=np.float64)
            esb = np.array([e[5] for e in vw.edge_obs], dtype=np.float64)
            eis = np.array([1.0 / e[6] for e in vw.edge_obs], dtype=np.float64)
        else:
            ea = eb = np.zeros((0, 3), dtype=np.float64)
            ee = np.zeros((0,), dtype=np.int64)
            en = np.zeros((0, 2), dtype=np.float64)
            esa = esb = eis = np.zeros((0,), dtype=np.float64)

        if vw.disp_obs:
            rays = np.array(
                [[(d[1] - cx) / fx, (d[2] - cy) / fy, 1.0] for d in vw.disp_obs],
                dtype=np.float64,
            )
            fids = np.array([face_to_id[d[5]] for d in vw.disp_obs], dtype=np.int64)
            dm = np.array([d[3] for d in vw.disp_obs], dtype=np.float64)
            dis = np.array([1.0 / d[4] for d in vw.disp_obs], dtype=np.float64)
        else:
            rays = np.zeros((0, 3), dtype=np.float64)
            fids = np.zeros((0,), dtype=np.int64)
            dm = dis = np.zeros((0,), dtype=np.float64)

        packed.append(
            {
                "ea": ea,
                "eb": eb,
                "ee": ee,
                "en": en,
                "esa": esa,
                "esb": esb,
                "eis": eis,
                "rays": rays,
                "fids": fids,
                "dm": dm,
                "dis": dis,
            }
        )
    return packed


def _eval_residuals(
    state: np.ndarray,
    packed_views: list[dict[str, np.ndarray]],
    cam: dict[str, Any],
    up_axis: np.ndarray,
    nominal_yaws_deg: list[float],
    *,
    anchor_view0: bool = False,
) -> np.ndarray:
    fx, fy, cx, cy = cam["fx"], cam["fy"], cam["cx"], cam["cy"]
    B = cam["baseline_mm"]
    d_cx = cam.get("d_cx", 0.0)
    mid_eye = np.array([0.5 * B, 0.0, 0.0], dtype=np.float64)

    d_cur = np.maximum(5.0, state[0:3])
    cb_cur = state[3:6]
    chunks: list[np.ndarray] = []
    for k, pv in enumerate(packed_views):
        off = 6 + 6 * k
        dt = state[off : off + 3]
        roll_deg = np.rad2deg(state[off + 3])
        tilt_deg = np.rad2deg(state[off + 4])
        yaw_deg = nominal_yaws_deg[k] + np.rad2deg(state[off + 5])
        axes_k = make_upright_axes(up_axis, yaw_deg, roll_deg=roll_deg, tilt_deg=tilt_deg)
        bc_k = cb_cur + dt

        dt_v = float(np.dot(dt, up_axis))
        dt_h = dt - dt_v * up_axis
        h_sig = 1.0 if (anchor_view0 and k == 0) else 18.0
        v_sig = 0.5 if (anchor_view0 and k == 0) else 3.5
        reg = np.array(
            [
                dt_h[0] / h_sig,
                dt_h[1] / h_sig,
                dt_h[2] / h_sig,
                dt_v / v_sig,
                state[off + 3] / np.deg2rad(1.8),
                state[off + 4] / np.deg2rad(1.8),
            ],
            dtype=np.float64,
        )
        chunks.append(reg)

        if pv["ea"].shape[0] > 0:
            pa = bc_k[None, :] + (pv["ea"] * d_cur[None, :]) @ axes_k
            pb = bc_k[None, :] + (pv["eb"] * d_cur[None, :]) @ axes_k
            za = np.maximum(50.0, pa[:, 2])
            zb = np.maximum(50.0, pb[:, 2])
            is_r = pv["ee"] == 1
            xa = pa[:, 0] - np.where(is_r, B, 0.0)
            xb = pb[:, 0] - np.where(is_r, B, 0.0)
            cx_e = np.where(is_r, cx - d_cx, cx)
            ua = fx * xa / za + cx_e
            va = fy * pa[:, 1] / za + cy
            ub = fx * xb / zb + cx_e
            vb = fy * pb[:, 1] / zb + cy
            en = pv["en"]
            ra = (en[:, 0] * ua + en[:, 1] * va - pv["esa"]) * pv["eis"]
            rb = (en[:, 0] * ub + en[:, 1] * vb - pv["esb"]) * pv["eis"]
            chunks.append(ra)
            chunks.append(rb)

        if pv["rays"].shape[0] > 0:
            center_k = bc_k + 0.5 * d_cur[2] * axes_k[2]
            normals = np.empty((3, 3), dtype=np.float64)
            offsets = np.empty(3, dtype=np.float64)
            for fid, ax_i in ((0, 1), (1, 0), (2, 2)):
                if ax_i == 2:
                    nf = axes_k[2]
                    pf = float(np.dot(nf, center_k) + 0.5 * d_cur[2])
                else:
                    n0 = axes_k[ax_i]
                    sgn = 1.0 if float(np.dot(n0, mid_eye - center_k)) >= 0.0 else -1.0
                    nf = sgn * n0
                    pf = float(np.dot(nf, center_k) + 0.5 * d_cur[ax_i])
                normals[fid] = nf
                offsets[fid] = pf

            fids = pv["fids"]
            nf_all = normals[fids]
            pf_all = offsets[fids]
            nr = np.sum(nf_all * pv["rays"], axis=1)
            good = (pf_all < -1e-2) & (nr < -1e-4)
            pred_d = np.where(good, fx * B * (nr / np.where(good, pf_all, -1.0)) + d_cx, 0.0)
            chunks.append((pred_d - pv["dm"]) * pv["dis"])

    return np.concatenate(chunks)


def _eval_jacobian(
    x: np.ndarray,
    r0: np.ndarray,
    packed_views: list[dict[str, np.ndarray]],
    cam: dict[str, Any],
    up_axis: np.ndarray,
    nominal_yaws_deg: list[float],
    *,
    anchor_view0: bool = False,
) -> np.ndarray:
    n_p = x.size
    J = np.zeros((r0.size, n_p), dtype=np.float64)
    for j in range(6):
        step = 1e-2
        xp = x.copy()
        xp[j] += step
        J[:, j] = (
            _eval_residuals(xp, packed_views, cam, up_axis, nominal_yaws_deg, anchor_view0=anchor_view0) - r0
        ) / step

    row_off = 0
    for k, pv in enumerate(packed_views):
        n_rows_k = 6 + 2 * pv["ea"].shape[0] + pv["rays"].shape[0]
        sub_pv = [pv]
        sub_yaw = [nominal_yaws_deg[k]]
        base_sub = np.concatenate((x[0:6], x[6 + 6 * k : 12 + 6 * k]))
        r0_k = r0[row_off : row_off + n_rows_k]
        sub_anchor = anchor_view0 and (k == 0)
        for loc_j in range(6):
            step = 1e-2 if loc_j < 3 else 1e-4
            xp = base_sub.copy()
            xp[6 + loc_j] += step
            rk = _eval_residuals(xp, sub_pv, cam, up_axis, sub_yaw, anchor_view0=sub_anchor)
            J[row_off : row_off + n_rows_k, 6 + 6 * k + loc_j] = (rk - r0_k) / step
        row_off += n_rows_k
    return J


def _run_lm_solve(
    x_init: np.ndarray,
    packed_views: list[dict[str, np.ndarray]],
    cam: dict[str, Any],
    up_axis: np.ndarray,
    nom_yaws: list[float],
    *,
    max_iters: int = 8,
    anchor_view0: bool = False,
) -> np.ndarray:
    K = len(packed_views)
    x = x_init.copy()
    r = _eval_residuals(x, packed_views, cam, up_axis, nom_yaws, anchor_view0=anchor_view0)
    cost = float(np.dot(r, r))
    lam = 1e-2
    for _ in range(max_iters):
        J = _eval_jacobian(x, r, packed_views, cam, up_axis, nom_yaws, anchor_view0=anchor_view0)
        jtj = J.T @ J
        jtr = J.T @ r
        diag = np.maximum(1e-6, np.diag(jtj))
        try:
            dx = -np.linalg.solve(jtj + lam * np.diag(diag), jtr)
        except np.linalg.LinAlgError:
            break
        dx[0:6] = np.clip(dx[0:6], -80.0, 80.0)
        for k in range(K):
            off = 6 + 6 * k
            dx[off : off + 3] = np.clip(dx[off : off + 3], -35.0, 35.0)
            dx[off + 3 : off + 6] = np.clip(dx[off + 3 : off + 6], -0.35, 0.35)

        x_new = x + dx
        x_new[0:3] = np.maximum(8.0, x_new[0:3])
        r_new = _eval_residuals(x_new, packed_views, cam, up_axis, nom_yaws, anchor_view0=anchor_view0)
        new_cost = float(np.dot(r_new, r_new))
        if new_cost < cost:
            x = x_new
            r = r_new
            cost = new_cost
            lam = max(1e-5, lam * 0.4)
            if float(np.linalg.norm(dx)) < 5e-3:
                break
        else:
            lam = min(1e4, lam * 5.0)
    return x


def estimate_initial_box_from_obs0(
    obs0: SimulatedViewObs,
    cam: dict[str, Any],
    up_axis: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Fit View-0 observed candidate box ONLY from View-0's noisy stereo observations.

    NEVER reads ground truth dimensions, position, or yaw!
    Uses noisy disparities + observed 2D left-image bounding span to build a coarse
    3D box seed, then refines via single-view LM on View-0 observations alone.
    """
    fx, fy, cx, cy = cam["fx"], cam["fy"], cam["cx"], cam["cy"]
    B = cam["baseline_mm"]
    d_cx = cam.get("d_cx", 0.0)

    # 1. Coarse depth & 3D center strictly from noisy View-0 disparities & 2D pixels
    if obs0.disp_obs:
        ds = np.array([d[3] for d in obs0.disp_obs], dtype=np.float64)
        us = np.array([d[1] for d in obs0.disp_obs], dtype=np.float64)
        vs = np.array([d[2] for d in obs0.disp_obs], dtype=np.float64)
        d_eff = np.maximum(0.5, ds - d_cx)
        zs = fx * B / d_eff
        z_est = float(np.median(zs))
        u_mid = float(np.median(us))
        v_bot = float(np.max(obs0.obs_left_uv_pts[:, 1])) if obs0.obs_left_uv_pts.shape[0] >= 2 else float(np.max(vs))
    elif obs0.obs_left_uv_pts.shape[0] >= 2:
        # Unclipped edges without interior disparity (e.g. too close/clipped or tiny)
        z_est = float(fx * B / max(2.0, 0.5 * (cam.get("disp_min", 1.0) + cam.get("disp_max", 94.0))))
        u_mid = float(np.mean(obs0.obs_left_uv_pts[:, 0]))
        v_bot = float(np.max(obs0.obs_left_uv_pts[:, 1]))
    else:
        # Completely clipped/blind View 0: return coarse out-of-range box so planner sees clipping
        return (
            np.array([240.0, 110.0, 140.0], dtype=np.float64),
            np.array([0.0, 40.0, float(fx * B / (cam.get("disp_max", 94.0) + 10.0))], dtype=np.float64),
            0.0,
        )

    if obs0.obs_left_uv_pts.shape[0] >= 2:
        u_span = float(np.ptp(obs0.obs_left_uv_pts[:, 0]))
        v_span = float(np.ptp(obs0.obs_left_uv_pts[:, 1]))
        u_mid = float(0.5 * (np.min(obs0.obs_left_uv_pts[:, 0]) + np.max(obs0.obs_left_uv_pts[:, 0])))
        v_bot = float(np.max(obs0.obs_left_uv_pts[:, 1]))
    else:
        u_span = 120.0
        v_span = 80.0

    L_seed = float(np.clip(u_span * z_est / fx * 0.90, 40.0, 600.0))
    H_seed = float(np.clip(v_span * z_est / fy * 0.85, 30.0, 500.0))
    # Coarse aspect guess when narrow side has not yet been fitted (no truth!)
    W_seed = float(np.clip(0.42 * L_seed, 25.0, L_seed))
    x_est = (u_mid - cx) * z_est / fx
    y_bot_est = (v_bot - cy) * z_est / fy
    # Front wall is ~W/2 closer than bottom center along +Z
    bc_seed = np.array([x_est, y_bot_est, z_est + 0.45 * W_seed], dtype=np.float64)

    if len(obs0.edge_obs) < 4:
        return np.array([L_seed, W_seed, H_seed], dtype=np.float64), bc_seed, 0.0

    # 2. Coarse yaw search from View-0 residuals alone (zero ground truth!)
    packed0 = _pack_views_for_ba([obs0], cam)
    best_yaw = 0.0
    best_cost = float("inf")
    x_probe = np.zeros(12, dtype=np.float64)
    x_probe[0:3] = [L_seed, W_seed, H_seed]
    x_probe[3:6] = bc_seed
    for cand_yaw in (-45.0, -20.0, 0.0, 20.0, 45.0):
        r_c = _eval_residuals(x_probe, packed0, cam, up_axis, [cand_yaw], anchor_view0=True)
        c_val = float(np.dot(r_c, r_c))
        if c_val < best_cost:
            best_cost = c_val
            best_yaw = cand_yaw

    # 3. Single-view LM fit on View-0 observations alone
    x_fit = _run_lm_solve(x_probe, packed0, cam, up_axis, [best_yaw], max_iters=10, anchor_view0=True)
    dims_obs = np.maximum(10.0, x_fit[0:3])
    bc_obs = x_fit[3:6]
    yaw_obs = best_yaw + float(np.rad2deg(x_fit[11]))
    # Canonicalize L >= W if single-view fit swapped them
    if dims_obs[1] > dims_obs[0]:
        dims_obs[0], dims_obs[1] = dims_obs[1], dims_obs[0]
        yaw_obs += 90.0
    # Wrap yaw into (-90, 90]
    yaw_obs = float(((yaw_obs + 90.0) % 180.0) - 90.0)
    return dims_obs, bc_obs, yaw_obs


def _estimate_view_yaw_from_obs(
    obs_k: SimulatedViewObs,
    obs_dims: np.ndarray,
    obs_bc: np.ndarray,
    yaw_prior_deg: float,
    cam: dict[str, Any],
    up_axis: np.ndarray,
) -> float:
    """Estimate View-k observed yaw from View-k's own measurements starting at yaw_prior_deg."""
    if not obs_k.safe_in_frame or len(obs_k.edge_obs) < 4:
        return yaw_prior_deg
    packed_k = _pack_views_for_ba([obs_k], cam)
    x0 = np.zeros(12, dtype=np.float64)
    x0[0:3] = obs_dims
    x0[3:6] = obs_bc
    x_fit = _run_lm_solve(x0, packed_k, cam, up_axis, [yaw_prior_deg], max_iters=4, anchor_view0=False)
    return yaw_prior_deg + float(np.rad2deg(x_fit[11]))


def estimate_posterior_geometry(
    views: list[SimulatedViewObs],
    scene: SyntheticScene,
    init_dims: np.ndarray,
    init_bc: np.ndarray,
    nominal_yaws_deg: list[float],
) -> dict[str, float]:
    """Independent damped Gauss-Newton multi-view posterior solver (measurement-only init)."""
    cam = scene.camera
    up_axis = tilted_up_axis(scene.pitch_deg)
    valid_views = [v for v in views if v.safe_in_frame and (len(v.edge_obs) > 0 or len(v.disp_obs) > 0)]
    if not valid_views:
        return {
            "err_L": 1.0,
            "err_W": 1.0,
            "err_H": 1.0,
            "err_D": 1.0,
            "err_V": 1.0,
            "worst_edge_err": 1.0,
            "worst_4_err": 1.0,
        }

    nom_yaws = [
        nominal_yaws_deg[i]
        for i, v in enumerate(views)
        if v.safe_in_frame and (len(v.edge_obs) > 0 or len(v.disp_obs) > 0)
    ]
    packed_views = _pack_views_for_ba(valid_views, cam)
    K = len(valid_views)
    x0 = np.zeros(6 + 6 * K, dtype=np.float64)
    x0[0:3] = np.asarray(init_dims, dtype=np.float64)
    x0[3:6] = np.asarray(init_bc, dtype=np.float64)

    x = _run_lm_solve(x0, packed_views, cam, up_axis, nom_yaws, max_iters=10, anchor_view0=False)

    L_t, W_t, H_t = scene.true_dims_mm
    L_e, W_e, H_e = float(x[0]), float(x[1]), float(x[2])
    mid = np.array([0.5 * cam["baseline_mm"], 0.0, 0.0], dtype=np.float64)
    c_true = np.asarray(scene.true_bottom_center_mm, dtype=np.float64) + 0.5 * H_t * up_axis
    c_est = x[3:6] + 0.5 * H_e * up_axis
    D_t = float(np.linalg.norm(c_true - mid))
    D_e = float(np.linalg.norm(c_est - mid))

    err_L = abs(L_e - L_t) / L_t
    err_W = abs(W_e - W_t) / W_t
    err_H = abs(H_e - H_t) / H_t
    err_D = abs(D_e - D_t) / D_t
    err_V = abs(L_e * W_e * H_e - L_t * W_t * H_t) / (L_t * W_t * H_t)

    return {
        "err_L": float(err_L),
        "err_W": float(err_W),
        "err_H": float(err_H),
        "err_D": float(err_D),
        "err_V": float(err_V),
        "worst_edge_err": float(max(err_L, err_W, err_H)),
        "worst_4_err": float(max(err_L, err_W, err_H, err_D)),
    }


# ---------------------------------------------------------------------------
# Three Fair Comparison Policies (NONE sees ground truth or future images!)
# ---------------------------------------------------------------------------

def fixed_angle_policy(
    obs_model: dict[str, Any],
    cam: dict[str, Any],
    history: list[dict[str, Any]],
) -> dict[str, Any]:
    """Baseline A: blind fixed +35 deg turn, stops after 3 views."""
    if len(history) >= 2:
        return {"action": "stop", "delta_deg": 0.0}
    return {"action": "turn", "delta_deg": 35.0}


def visibility_baseline_policy(
    obs_model: dict[str, Any],
    cam: dict[str, Any],
    history: list[dict[str, Any]],
) -> dict[str, Any]:
    """Baseline B: faithful equivalent of V20 pose_advice / vantage visibility heuristic."""
    if len(history) >= 2:
        return {"action": "stop", "delta_deg": 0.0}

    bc = np.asarray(obs_model["bottom_center_mm"], dtype=np.float64)
    dims = np.asarray(obs_model["dims_mm"], dtype=np.float64)
    axes = np.asarray(obs_model["axes"], dtype=np.float64)
    up = axes[2]
    mid = np.array([0.5 * cam["baseline_mm"], 0.0, 0.0], dtype=np.float64)

    def _rot_axes(deg: float) -> np.ndarray:
        r = np.deg2rad(deg)
        c, s = np.cos(r), np.sin(r)
        out = np.empty_like(axes)
        for i in range(3):
            v = axes[i]
            par = np.dot(v, up) * up
            out[i] = par + (v - par) * c + np.cross(up, v) * s
        out[2] = up
        return out

    def _min_wall_ap(ax: np.ndarray) -> float:
        center = bc + 0.5 * dims[2] * ax[2]
        aps: list[float] = []
        for axis_i in (0, 1):
            n0 = ax[axis_i]
            sgn = 1.0 if float(np.dot(n0, mid - center)) >= 0.0 else -1.0
            n = sgn * n0
            p = float(np.dot(n, center) + 0.5 * dims[axis_i])
            if p >= -1e-2 or p >= cam["baseline_mm"] * n[0] - 1e-2:
                return 0.0
            if axis_i == 1:
                ql = np.array([[-0.5, 0.5 * sgn, 0.0], [0.5, 0.5 * sgn, 0.0],
                               [0.5, 0.5 * sgn, 1.0], [-0.5, 0.5 * sgn, 1.0]])
            else:
                ql = np.array([[0.5 * sgn, -0.5, 0.0], [0.5 * sgn, 0.5, 0.0],
                               [0.5 * sgn, 0.5, 1.0], [0.5 * sgn, -0.5, 1.0]])
            q3 = bc + (ql * dims) @ ax
            l2, r2, _, z = proj_stereo(q3, cam)
            if float(np.min(z)) <= 80.0:
                return 0.0
            aps.append(min(_quad_aperture(l2), _quad_aperture(r2)))
        return min(aps)

    angles = np.arange(-65.0, 65.5, 1.0)
    safe = np.array([corners_safe(box_corners(bc, dims, _rot_axes(float(a))), cam) for a in angles], dtype=bool)
    z0 = 65
    if not safe[z0]:
        return {"action": "reposition", "delta_deg": None}
    reach = safe.copy()
    reach[: z0 + 1] = np.logical_and.accumulate(safe[z0::-1])[::-1]
    reach[z0:] = np.logical_and.accumulate(safe[z0:])

    center = bc + 0.5 * dims[2] * up
    v_ray = center - mid
    v_hat = v_ray / max(1e-9, float(np.linalg.norm(v_ray)))
    hist_yaws = [0.0] + [float(h["delta_from_current_deg"]) for h in history]
    hist_facings = [np.abs(_rot_axes(hy) @ v_hat) for hy in hist_yaws]

    cands = np.r_[np.arange(-60.0, -19.0, 5.0), np.arange(20.0, 61.0, 5.0)]
    ok_list: list[tuple[float, float, float]] = []
    for cand in cands:
        idx = z0 + int(cand)
        if not bool(np.all(reach[idx - 5 : idx + 6])):
            continue
        w_min = min(_min_wall_ap(_rot_axes(float(cand + off))) for off in (-5.0, 0.0, 5.0))
        if w_min < 22.0:
            continue
        sep_min = float("inf")
        for off in (-5.0, 0.0, 5.0):
            f_c = np.abs(_rot_axes(float(cand + off)) @ v_hat)
            angs = [float(np.rad2deg(np.arccos(np.clip(np.dot(f_c, hf), -1.0, 1.0)))) for hf in hist_facings]
            sep_min = min(sep_min, max(angs))
        if sep_min < 15.0:
            continue
        ok_list.append((float(cand), float(w_min), float(sep_min)))

    if not ok_list:
        return {"action": "reposition", "delta_deg": None}

    max_w = max(item[1] for item in ok_list)
    near_best = [item for item in ok_list if item[1] >= max_w - 1.0]
    best = min(near_best, key=lambda item: (abs(item[0]), -item[2], -item[1]))
    return {"action": "turn", "delta_deg": best[0]}


def v21_policy(
    obs_model: dict[str, Any],
    cam: dict[str, Any],
    history: list[dict[str, Any]],
) -> dict[str, Any]:
    """V21 coupled-observability policy calling geometry_v11.v21.next_view.propose."""
    return v21_propose(obs_model, cam, history)


# ---------------------------------------------------------------------------
# Multi-view closed-loop synthetic rollout for one scene & policy
# ---------------------------------------------------------------------------

def run_trial(
    scene: SyntheticScene,
    policy_fn: Callable[[dict[str, Any], dict[str, Any], list[dict[str, Any]]], dict[str, Any]],
    seed: int,
) -> dict[str, Any]:
    """Run one multi-view rollout using measurement-only View-0 initialization."""
    rng = np.random.default_rng(seed)
    up = tilted_up_axis(scene.pitch_deg)
    true_bc0 = np.asarray(scene.true_bottom_center_mm, dtype=np.float64)

    # View 0 physical capture
    yaw_true_0 = scene.initial_yaw_deg
    axes_true_0 = make_upright_axes(up, yaw_true_0)
    obs0 = simulate_stereo_observation(scene, true_bc0, axes_true_0, yaw_true_0, rng)

    # Fit initial observed box strictly from View-0 measurements (NO ground truth!)
    obs_dims, obs_bc, obs_yaw = estimate_initial_box_from_obs0(obs0, scene.camera, up)
    # Apply explicit upstream detector bias ONLY for bad-init counterexample scenarios
    if any(abs(b) > 1e-9 for b in scene.init_dim_rel_bias) or abs(scene.init_yaw_bias_deg) > 1e-9:
        obs_dims = np.maximum(10.0, obs_dims * (1.0 + np.asarray(scene.init_dim_rel_bias, dtype=np.float64)))
        if obs_dims[1] > obs_dims[0]:
            obs_dims[0], obs_dims[1] = obs_dims[1], obs_dims[0]
        obs_yaw = obs_yaw + scene.init_yaw_bias_deg

    views: list[SimulatedViewObs] = [obs0]
    nominal_yaws: list[float] = [obs_yaw]
    hist_rel_yaws: list[float] = []
    actions_taken: list[str] = []
    turns_deg: list[float] = []

    cur_true_yaw = yaw_true_0
    cur_obs_yaw = obs_yaw

    for _step in range(scene.max_turns):
        cur_axes_obs = make_upright_axes(up, cur_obs_yaw)
        obs_model = {
            "bottom_center_mm": obs_bc.copy(),
            "dims_mm": obs_dims.copy(),
            "axes": cur_axes_obs,
        }
        hist_payload = [{"delta_from_current_deg": dy, "quality": 0.95} for dy in hist_rel_yaws]
        decision = policy_fn(obs_model, scene.camera, hist_payload)
        act = str(decision.get("action", "reject"))
        actions_taken.append(act)

        if act != "turn" or decision.get("delta_deg") is None:
            break

        cmd_delta = float(decision["delta_deg"])
        turns_deg.append(cmd_delta)

        # Hidden physical execution with realistic hand-turn error, pivot slip, and tilt
        actual_delta = cmd_delta + scene.actual_yaw_error_deg + float(rng.normal(0.0, scene.yaw_error_random_std_deg))
        cur_true_yaw += actual_delta

        slip_local = np.array(
            [
                scene.pivot_slip_fixed_mm[0] + float(rng.normal(0.0, scene.pivot_slip_std_mm)),
                scene.pivot_slip_fixed_mm[1] + float(rng.normal(0.0, scene.pivot_slip_std_mm)),
                float(rng.normal(0.0, 1.0)),
            ],
            dtype=np.float64,
        )
        base_axes = make_upright_axes(up, 0.0)
        true_bc_k = true_bc0 + slip_local @ base_axes
        roll_k = float(rng.normal(0.0, scene.tilt_jitter_std_deg))
        tilt_k = float(rng.normal(0.0, scene.tilt_jitter_std_deg))
        true_axes_k = make_upright_axes(up, cur_true_yaw, roll_deg=roll_k, tilt_deg=tilt_k)

        obs_k = simulate_stereo_observation(scene, true_bc_k, true_axes_k, cur_true_yaw, rng)
        views.append(obs_k)

        # Estimate new observed yaw from View-k's own measurements starting from commanded angle
        new_obs_yaw = _estimate_view_yaw_from_obs(
            obs_k, obs_dims, obs_bc, cur_obs_yaw + cmd_delta, scene.camera, up
        )
        obs_step_delta = new_obs_yaw - cur_obs_yaw
        cur_obs_yaw = new_obs_yaw
        nominal_yaws.append(cur_obs_yaw)
        hist_rel_yaws = [dy - obs_step_delta for dy in hist_rel_yaws] + [-obs_step_delta]

    errs = estimate_posterior_geometry(views, scene, obs_dims, obs_bc, nominal_yaws)

    any_clipped = any(not v.safe_in_frame for v in views[1:]) if len(views) > 1 else (not views[0].safe_in_frame)
    long_seen = any(v.safe_in_frame and v.wall_valid_patches["long_wall"] >= 4 for v in views)
    narrow_seen = any(v.safe_in_frame and v.wall_valid_patches["narrow_wall"] >= 4 for v in views)
    yaws_valid = [v.true_yaw_deg for v in views if v.safe_in_frame]
    ang_span = float(max(yaws_valid) - min(yaws_valid)) if len(yaws_valid) >= 2 else 0.0

    dist_m = float(np.linalg.norm(true_bc0 - np.array([0.5 * scene.camera["baseline_mm"], 0.0, 0.0]))) / 1000.0
    tol_pass = 0.015 if dist_m <= 1.2 else (0.025 if dist_m <= 2.2 else 0.035)
    pass_4 = bool((not any_clipped) and errs["worst_4_err"] < tol_pass)

    return {
        **errs,
        "any_clipped": any_clipped,
        "both_walls_supported": bool(long_seen and narrow_seen),
        "narrow_wall_supported": bool(narrow_seen),
        "ang_span_deg": ang_span,
        "n_views": len(views),
        "pass_4": pass_4,
        "reposition_triggered": "reposition" in actions_taken,
        "stop_triggered": "stop" in actions_taken,
        "actions": actions_taken,
        "turns_deg": turns_deg,
    }


def evaluate_scene_across_policies(
    scene: SyntheticScene,
    n_trials: int = 8,
    base_seed: int = 20270103,
) -> dict[str, dict[str, Any]]:
    """Compare Fixed-Angle, Visibility Baseline, and V21 on identical seeded trials."""
    policies = {
        "fixed_35": fixed_angle_policy,
        "visibility": visibility_baseline_policy,
        "v21_next_view": v21_policy,
    }
    summary: dict[str, dict[str, Any]] = {}
    for pname, pfn in policies.items():
        trials = [run_trial(scene, pfn, base_seed + t) for t in range(n_trials)]
        summary[pname] = {
            "med_err_W_pct": float(np.median([r["err_W"] for r in trials]) * 100.0),
            "med_err_H_pct": float(np.median([r["err_H"] for r in trials]) * 100.0),
            "med_err_D_pct": float(np.median([r["err_D"] for r in trials]) * 100.0),
            "med_err_V_pct": float(np.median([r["err_V"] for r in trials]) * 100.0),
            "med_worst4_pct": float(np.median([r["worst_4_err"] for r in trials]) * 100.0),
            "p90_worst4_pct": float(np.percentile([r["worst_4_err"] for r in trials], 90) * 100.0),
            "clip_rate_pct": float(np.mean([r["any_clipped"] for r in trials]) * 100.0),
            "both_walls_pct": float(np.mean([r["both_walls_supported"] for r in trials]) * 100.0),
            "pass4_rate_pct": float(np.mean([r["pass_4"] for r in trials]) * 100.0),
            "reposition_rate_pct": float(np.mean([r["reposition_triggered"] for r in trials]) * 100.0),
            "stop_rate_pct": float(np.mean([r["stop_triggered"] for r in trials]) * 100.0),
            "avg_views": float(np.mean([r["n_views"] for r in trials])),
            "sample_turns": trials[0]["turns_deg"],
            "sample_actions": trials[0]["actions"],
        }
    return summary
