"""Pure-NumPy planar face geometry, binocular projection, and safe interior sampling."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

from .types import FACE_DEFS, FacePhaseConfig

_QUAD_NEXT = np.array([1, 2, 3, 0], dtype=np.intp)
_QUAD_PREV = np.array([3, 0, 1, 2], dtype=np.intp)


@dataclass(frozen=True)
class StereoCamera:
    fx: float
    fy: float
    cx: float
    cy: float
    baseline_mm: float
    d_cx: float
    width: int
    height: int

    @classmethod
    def from_dict(cls, cam: dict[str, Any], width: int, height: int) -> "StereoCamera":
        fx = float(cam["fx"])
        fy = float(cam["fy"])
        cx = float(cam["cx"])
        cy = float(cam["cy"])
        baseline_mm = float(cam["baseline_mm"])
        d_cx = float(cam["d_cx"])
        if not (
            math.isfinite(fx)
            and math.isfinite(fy)
            and math.isfinite(cx)
            and math.isfinite(cy)
            and math.isfinite(baseline_mm)
            and math.isfinite(d_cx)
            and fx > 0.0
            and fy > 0.0
            and baseline_mm > 0.0
        ):
            raise ValueError("Invalid camera parameters")
        if width < 16 or height < 16:
            raise ValueError(f"Invalid image dimensions: {(height, width)}")
        return cls(
            fx=fx,
            fy=fy,
            cx=cx,
            cy=cy,
            baseline_mm=baseline_mm,
            d_cx=d_cx,
            width=int(width),
            height=int(height),
        )


@dataclass(frozen=True)
class FacePlane:
    """Exact 3D plane and binocular image-space geometry for one cuboid face."""

    face_id: int
    name: str
    axis: int
    side: int
    corner_indices: tuple[int, int, int, int]
    quad_3d: np.ndarray        # (4, 3) float64
    quad_left: np.ndarray      # (4, 2) float64
    quad_right: np.ndarray     # (4, 2) float64
    normal: np.ndarray         # (3,) unit outward normal
    plane_p: float             # n · X = plane_p
    a_u: float                 # d_model(u, v) = a_u * u + a_v * v + a_0
    a_v: float
    a_0: float
    cos_incidence: float
    visible: bool
    in_frame: bool
    hp_left_raw: np.ndarray | None   # (4, 3) un-inset inward half-planes in left image
    hp_right_raw: np.ndarray | None  # (4, 3) un-inset inward half-planes in right image


def project_stereo(pts_3d: np.ndarray, cam: StereoCamera) -> tuple[np.ndarray, np.ndarray]:
    """Project (..., 3) left-camera mm coordinates into (left_uv, right_uv)."""
    z = pts_3d[..., 2]
    inv_z = 1.0 / np.maximum(1e-6, z)
    u_l = cam.fx * pts_3d[..., 0] * inv_z + cam.cx
    v_l = cam.fy * pts_3d[..., 1] * inv_z + cam.cy
    disp = cam.fx * cam.baseline_mm * inv_z + cam.d_cx
    u_r = u_l - disp
    left = np.stack([u_l, v_l], axis=-1)
    right = np.stack([u_r, v_l], axis=-1)
    return left, right


def build_inward_halfplanes(quad: np.ndarray) -> np.ndarray | None:
    """Return (4, 3) unit inward half-planes (nx, ny, c) where nx*u + ny*v + c >= 0 inside."""
    edges = quad[_QUAD_NEXT] - quad
    nx = -edges[:, 1]
    ny = edges[:, 0]
    lengths = np.hypot(nx, ny)
    if float(lengths.min()) <= 1e-4:
        return None
    nx = nx / lengths
    ny = ny / lengths
    centroid = quad.mean(axis=0)
    dots = (centroid[0] - quad[:, 0]) * nx + (centroid[1] - quad[:, 1]) * ny
    signs = np.sign(dots)
    if np.any(signs == 0.0) or abs(float(signs.sum())) < 3.5:
        return None
    nx = nx * signs
    ny = ny * signs
    c = -(quad[:, 0] * nx + quad[:, 1] * ny)
    # Verify convexity: every vertex must lie on the non-negative side of all 4 edges.
    vals = quad[:, 0:1] * nx[None, :] + quad[:, 1:2] * ny[None, :] + c[None, :]
    if float(vals.min()) < -1e-3:
        return None
    return np.column_stack([nx, ny, c])


def inset_halfplanes(hp: np.ndarray, pad_x: float, pad_y: float) -> np.ndarray:
    """Shift inward half-planes by support function of [-pad_x, pad_x] x [-pad_y, pad_y]."""
    out = hp.copy()
    out[:, 2] = hp[:, 2] - (np.abs(hp[:, 0]) * float(pad_x) + np.abs(hp[:, 1]) * float(pad_y))
    return out


def extract_face_planes(
    corners: np.ndarray,
    cam: StereoCamera,
    cfg: FacePhaseConfig,
) -> list[FacePlane]:
    """Build exact 3D plane, binocular visibility, and affine disparity model for all 6 faces."""
    xyz = np.asarray(corners, dtype=np.float64)
    if xyz.shape != (8, 3) or not np.all(np.isfinite(xyz)):
        raise ValueError("corners must be finite ndarray of shape (8, 3)")

    box_center = xyz.mean(axis=0)
    all_left, all_right = project_stereo(xyz, cam)
    o_r = np.array([cam.baseline_mm, 0.0, 0.0], dtype=np.float64)

    planes: list[FacePlane] = []
    for face_id, name, axis, side, cids in FACE_DEFS:
        idx = list(cids)
        quad_3d = xyz[idx]
        quad_l = all_left[idx]
        quad_r = all_right[idx]

        # Outward unit normal from quad diagonals (robust to any axis handedness).
        diag1 = quad_3d[2] - quad_3d[0]
        diag2 = quad_3d[3] - quad_3d[1]
        n = np.cross(diag1, diag2)
        n_norm = float(np.linalg.norm(n))
        face_center = quad_3d.mean(axis=0)

        if n_norm <= 1e-9 or float(quad_3d[:, 2].min()) <= cfg.min_z_mm:
            planes.append(
                FacePlane(
                    face_id=face_id,
                    name=name,
                    axis=axis,
                    side=side,
                    corner_indices=cids,
                    quad_3d=quad_3d,
                    quad_left=quad_l,
                    quad_right=quad_r,
                    normal=np.zeros(3, dtype=np.float64),
                    plane_p=0.0,
                    a_u=0.0,
                    a_v=0.0,
                    a_0=0.0,
                    cos_incidence=0.0,
                    visible=False,
                    in_frame=False,
                    hp_left_raw=None,
                    hp_right_raw=None,
                )
            )
            continue

        n = n / n_norm
        if float(np.dot(n, face_center - box_center)) < 0.0:
            n = -n

        plane_p = float(np.dot(n, face_center))

        # Viewing incidence cosines from left and right optical centers.
        vl = -face_center
        vr = o_r - face_center
        cos_l = float(np.dot(n, vl) / max(1e-9, float(np.linalg.norm(vl))))
        cos_r = float(np.dot(n, vr) / max(1e-9, float(np.linalg.norm(vr))))
        cos_inc = min(cos_l, cos_r)

        # Front-facing to BOTH eyes requires plane_p < 0 and plane_p < B * n_x.
        front_both = (
            (plane_p < -1e-2)
            and (plane_p < cam.baseline_mm * float(n[0]) - 1e-2)
            and (cos_inc >= cfg.min_cos_incidence)
        )

        if not front_both:
            planes.append(
                FacePlane(
                    face_id=face_id,
                    name=name,
                    axis=axis,
                    side=side,
                    corner_indices=cids,
                    quad_3d=quad_3d,
                    quad_left=quad_l,
                    quad_right=quad_r,
                    normal=n,
                    plane_p=plane_p,
                    a_u=0.0,
                    a_v=0.0,
                    a_0=0.0,
                    cos_incidence=max(0.0, cos_inc),
                    visible=False,
                    in_frame=False,
                    hp_left_raw=None,
                    hp_right_raw=None,
                )
            )
            continue

        # Exact affine disparity plane: d_model(u, v) = a_u * u + a_v * v + a_0
        scale = cam.fx * cam.baseline_mm / plane_p
        a_u = float(scale * (n[0] / cam.fx))
        a_v = float(scale * (n[1] / cam.fy))
        a_0 = float(
            scale * (n[2] - n[0] * cam.cx / cam.fx - n[1] * cam.cy / cam.fy) + cam.d_cx
        )

        # Check frame overlap of left and right projected quads.
        l_overlap = (
            float(quad_l[:, 0].max()) > 0.0
            and float(quad_l[:, 0].min()) < float(cam.width - 1)
            and float(quad_l[:, 1].max()) > 0.0
            and float(quad_l[:, 1].min()) < float(cam.height - 1)
        )
        r_overlap = (
            float(quad_r[:, 0].max()) > 0.0
            and float(quad_r[:, 0].min()) < float(cam.width - 1)
        )
        in_frame = bool(l_overlap and r_overlap)

        hp_l = build_inward_halfplanes(quad_l) if in_frame else None
        hp_r = build_inward_halfplanes(quad_r) if in_frame else None

        planes.append(
            FacePlane(
                face_id=face_id,
                name=name,
                axis=axis,
                side=side,
                corner_indices=cids,
                quad_3d=quad_3d,
                quad_left=quad_l,
                quad_right=quad_r,
                normal=n,
                plane_p=plane_p,
                a_u=a_u,
                a_v=a_v,
                a_0=a_0,
                cos_incidence=cos_inc,
                visible=True,
                in_frame=in_frame,
                hp_left_raw=hp_l,
                hp_right_raw=hp_r,
            )
        )

    return planes


def resolve_patch_geometry(cam: StereoCamera, cfg: FacePhaseConfig) -> tuple[int, float]:
    """Scale patch half-size and edge guard gently with image resolution."""
    res_scale = max(1.0, float(cam.width) / 640.0)
    r_p = int(np.clip(round(cfg.base_patch_half_px * (0.5 + 0.5 * res_scale)), cfg.base_patch_half_px, cfg.max_patch_half_px))
    edge_guard = float(cfg.base_edge_guard_px * (0.5 + 0.5 * res_scale))
    return r_p, edge_guard


def _assemble_safe_constraints(
    face: FacePlane,
    cam: StereoCamera,
    r_p: int,
    edge_guard: float,
    max_delta_px: float,
) -> np.ndarray | None:
    """Build 12 half-plane constraints in left (u, v) for strict binocular interior patches."""
    if face.hp_left_raw is None or face.hp_right_raw is None:
        return None

    # Left patch footprint + edge guard
    pad_l = float(r_p) + float(edge_guard)
    hp_l = inset_halfplanes(face.hp_left_raw, pad_l, pad_l)

    # Right patch footprint under affine warp u_R = (1 - a_u)*u - a_v*v - a_0 - delta
    # +2 px covers 4-tap horizontal cubic interpolation stencil [k-1, k, k+1, k+2]
    r_rx = (abs(1.0 - face.a_u) + abs(face.a_v)) * float(r_p) + float(max_delta_px) + 2.0
    pad_rx = r_rx + float(edge_guard)
    pad_ry = float(r_p) + float(edge_guard)
    hp_r = inset_halfplanes(face.hp_right_raw, pad_rx, pad_ry)

    # Pull right half-planes back to left (u, v):
    # a_r * ((1 - a_u)*u - a_v*v - a_0) + b_r * v + c_r >= 0
    c = np.empty((12, 3), dtype=np.float64)
    c[0:4] = hp_l
    ar = hp_r[:, 0]
    c[4:8, 0] = ar * (1.0 - face.a_u)
    c[4:8, 1] = hp_r[:, 1] - ar * face.a_v
    c[4:8, 2] = hp_r[:, 2] - ar * face.a_0

    # Left image bounds (allow 2 px extra for smoothed gradient stencil)
    b_l = float(r_p) + 2.0
    c[8] = (1.0, 0.0, -b_l)
    c[9] = (-1.0, 0.0, float(cam.width - 1) - b_l)

    # Right image horizontal bounds (exact cubic stencil + max_delta_px)
    xt_a = 1.0 - face.a_u
    xt_b = -face.a_v
    xt_c = -face.a_0
    c[10] = (xt_a, xt_b, xt_c - r_rx)
    c[11] = (-xt_a, -xt_b, -xt_c + (float(cam.width - 1) - r_rx))
    return c


def sample_interior_patch_centers(
    face: FacePlane,
    cam: StereoCamera,
    cfg: FacePhaseConfig,
    r_p: int,
    edge_guard: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Sample well-spaced integer left-image patch centers strictly inside binocular face interior.

    Returns:
      centers_uv: (K, 2) int32 pixel centers (u, v)
      coords_st:  (K, 2) float64 centered face-local coords (s, t) in [-0.5, 0.5]
      d_model:    (K,) float64 model disparity at each center
    """
    empty_uv = np.zeros((0, 2), dtype=np.int32)
    empty_st = np.zeros((0, 2), dtype=np.float64)
    empty_d = np.zeros((0,), dtype=np.float64)

    constraints = _assemble_safe_constraints(face, cam, r_p, edge_guard, cfg.max_delta_px)
    if constraints is None:
        return empty_uv, empty_st, empty_d

    # Exact scanline bounds of safe region in left image
    b_y = float(r_p) + 2.0
    y_min = max(int(math.ceil(b_y)), int(math.ceil(float(face.quad_left[:, 1].min()))))
    y_max = min(int(math.floor(cam.height - 1 - b_y)), int(math.floor(float(face.quad_left[:, 1].max()))))
    if y_max < y_min:
        return empty_uv, empty_st, empty_d

    # Also build face-local projection vectors to map any safe (u, v) -> (s, t) in [-0.5, 0.5]
    p0 = face.quad_3d[0]
    e1 = face.quad_3d[1] - p0
    e2 = face.quad_3d[3] - p0
    len1_sq = float(np.dot(e1, e1))
    len2_sq = float(np.dot(e2, e2))
    if len1_sq <= 1e-6 or len2_sq <= 1e-6:
        return empty_uv, empty_st, empty_d

    # Evaluate safe scanlines [lo(y), hi(y)]
    y_rows = np.arange(y_min, y_max + 1, dtype=np.float64)
    a_c = constraints[:, 0]
    b_c = constraints[:, 1]
    c_c = constraints[:, 2]
    rest = y_rows[:, None] * b_c[None, :] + c_c[None, :]

    pos = a_c > 1e-12
    neg = a_c < -1e-12
    zero = ~(pos | neg)

    lo = np.full(y_rows.size, float(r_p + 2), dtype=np.float64)
    hi = np.full(y_rows.size, float(cam.width - 1 - r_p - 2), dtype=np.float64)
    if np.any(pos):
        lo = np.maximum(lo, np.ceil(-rest[:, pos] / a_c[pos][None, :]).max(axis=1))
    if np.any(neg):
        hi = np.minimum(hi, np.floor(-rest[:, neg] / a_c[neg][None, :]).min(axis=1))

    valid_row = lo <= hi
    if np.any(zero):
        valid_row &= np.all(rest[:, zero] >= -1e-9, axis=1)
    if not np.any(valid_row):
        return empty_uv, empty_st, empty_d

    yv = y_rows[valid_row]
    lov = lo[valid_row]
    hiv = hi[valid_row]

    # Sample candidate grid directly in face-local (s, t) over the safe bounding range
    # to stay naturally aligned with slanted/trapezoidal faces.
    u_end = np.concatenate([lov, hiv])
    v_end = np.concatenate([yv, yv])
    rx = (u_end - cam.cx) / cam.fx
    ry = (v_end - cam.cy) / cam.fy
    denom = rx * face.normal[0] + ry * face.normal[1] + face.normal[2]
    good_ray = denom < -1e-6
    if not np.any(good_ray):
        return empty_uv, empty_st, empty_d
    t_ray = face.plane_p / denom[good_ray]
    hit_x = rx[good_ray] * t_ray - p0[0]
    hit_y = ry[good_ray] * t_ray - p0[1]
    hit_z = t_ray - p0[2]
    s_end = (hit_x * e1[0] + hit_y * e1[1] + hit_z * e1[2]) / len1_sq
    t_end = (hit_x * e2[0] + hit_y * e2[1] + hit_z * e2[2]) / len2_sq

    s_lo = max(0.02, float(s_end.min()))
    s_hi = min(0.98, float(s_end.max()))
    t_lo = max(0.02, float(t_end.min()))
    t_hi = min(0.98, float(t_end.max()))

    # Projected edge lengths in left image determine grid count
    edge1_px = float(np.hypot(*(face.quad_left[1] - face.quad_left[0]))) * max(0.05, s_hi - s_lo)
    edge2_px = float(np.hypot(*(face.quad_left[3] - face.quad_left[0]))) * max(0.05, t_hi - t_lo)
    min_stride = max(6.0, 1.15 * float(r_p))

    n_s = int(np.clip(round(edge1_px / min_stride) + 1, 1, cfg.max_grid_per_axis))
    n_t = int(np.clip(round(edge2_px / min_stride) + 1, 1, cfg.max_grid_per_axis))

    s_vals = np.array([0.5 * (s_lo + s_hi)]) if n_s == 1 else np.linspace(s_lo, s_hi, n_s)
    t_vals = np.array([0.5 * (t_lo + t_hi)]) if n_t == 1 else np.linspace(t_lo, t_hi, n_t)
    ss, tt = np.meshgrid(s_vals, t_vals, indexing="xy")
    ss_f = ss.ravel()
    tt_f = tt.ravel()

    pts_3d = p0[None, :] + ss_f[:, None] * e1[None, :] + tt_f[:, None] * e2[None, :]
    uv_l, _ = project_stereo(pts_3d, cam)
    u_int = np.rint(uv_l[:, 0]).astype(np.int32)
    v_int = np.rint(uv_l[:, 1]).astype(np.int32)

    # Filter strictly by all 12 safe half-plane constraints + y bounds
    u_f = u_int.astype(np.float64)
    v_f = v_int.astype(np.float64)
    ok = (v_f >= b_y) & (v_f <= float(cam.height - 1) - b_y)
    hp_vals = u_f[:, None] * a_c[None, :] + v_f[:, None] * b_c[None, :] + c_c[None, :]
    ok &= np.all(hp_vals >= -1e-9, axis=1)

    if not np.any(ok):
        return empty_uv, empty_st, empty_d

    cand_u = u_int[ok]
    cand_v = v_int[ok]

    # Greedy deduplication & minimum spacing so strongly foreshortened ends don't crowd
    min_sep_sq = (0.80 * float(r_p)) ** 2
    kept_u: list[int] = []
    kept_v: list[int] = []
    for u_i, v_i in zip(cand_u.tolist(), cand_v.tolist()):
        too_close = False
        for ku, kv in zip(kept_u, kept_v):
            du = u_i - ku
            dv = v_i - kv
            if du * du + dv * dv < min_sep_sq:
                too_close = True
                break
        if not too_close:
            kept_u.append(u_i)
            kept_v.append(v_i)

    if not kept_u:
        return empty_uv, empty_st, empty_d

    centers_uv = np.column_stack([np.array(kept_u, dtype=np.int32), np.array(kept_v, dtype=np.int32)])
    uf = centers_uv[:, 0].astype(np.float64)
    vf = centers_uv[:, 1].astype(np.float64)

    # Exact centered face-local (s, t) in [-0.5, 0.5] for each integer center
    rx_k = (uf - cam.cx) / cam.fx
    ry_k = (vf - cam.cy) / cam.fy
    t_k = face.plane_p / (rx_k * face.normal[0] + ry_k * face.normal[1] + face.normal[2])
    hx = rx_k * t_k - p0[0]
    hy = ry_k * t_k - p0[1]
    hz = t_k - p0[2]
    s_k = (hx * e1[0] + hy * e1[1] + hz * e1[2]) / len1_sq - 0.5
    t_k_loc = (hx * e2[0] + hy * e2[1] + hz * e2[2]) / len2_sq - 0.5
    coords_st = np.column_stack([np.clip(s_k, -0.5, 0.5), np.clip(t_k_loc, -0.5, 0.5)])

    d_model = face.a_u * uf + face.a_v * vf + face.a_0
    return centers_uv, coords_st, d_model


def horizontal_face_bounds_at_patch(
    hp_left_raw: np.ndarray,
    u_c: float,
    v_c: float,
    r_p: int,
    width: int,
) -> tuple[int, int]:
    """Compute safe horizontal lag range [min_lag, max_lag] keeping shifted left patch inside face."""
    hp = inset_halfplanes(hp_left_raw, float(r_p) + 1.5, float(r_p) + 1.5)
    # For shifted center (u_c + tau, v_c): a*(u_c + tau) + b*v_c + c >= 0
    rhs = -(hp[:, 0] * u_c + hp[:, 1] * v_c + hp[:, 2])
    a = hp[:, 0]
    lo = float(r_p + 1) - u_c
    hi = float(width - 2 - r_p) - u_c
    for ai, ri in zip(a, rhs):
        if ai > 1e-12:
            lo = max(lo, ri / ai)
        elif ai < -1e-12:
            hi = min(hi, ri / ai)
        elif ri > 1e-9:
            return 0, 0
    return int(math.ceil(lo)), int(math.floor(hi))
