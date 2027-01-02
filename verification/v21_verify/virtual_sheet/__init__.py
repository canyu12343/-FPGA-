"""Standalone synthetic fixed-camera ground checkerboard exposure generator.

Public entry point:
    render(
        cam,
        normal,
        height_mm,
        *,
        forward_mm,
        lateral_mm=0.0,
        yaw_deg=0.0,
        pitch_mm=24.0,
        seed=1,
        noise=1.25,
    ) -> ((left_u8, right_u8), truth)

Coordinate convention (matching virtual_rig.geometry):
  - Left rectified camera frame (mm): +x right, +y down, +z forward.
  - Left optical center at (0, 0, 0); right optical center at (+baseline_mm, 0, 0).
  - Support plane: n · X + h = 0 with unit normal `n` pointing upward toward the
    camera and `h = height_mm > 0`.
  - Plane origin P0 = orthogonal projection of stereo midpoint M = (B/2, 0, 0)
    onto the support plane.
  - Plane basis: Xf = unit projection of camera +X onto the plane; Zf = n x Xf.
  - Sheet center: C = P0 + forward_mm * Zf + lateral_mm * Xf.
  - Positive yaw_deg rotates the right end (+Xs) deeper (toward +Zf).
  - Landscape A4 white sheet 297 x 210 mm, 10 x 7 checkerboard squares of size
    `pitch_mm`, 9 x 6 = 54 inner corners ordered row-major from the farthest
    row's left side.

No side effects on import. Pure NumPy + OpenCV.
"""

from __future__ import annotations

import math
from typing import Any

import cv2
import numpy as np

__all__ = ["render"]

SHEET_WIDTH_MM = 297.0
SHEET_DEPTH_MM = 210.0
GRID_COLS = 10
GRID_ROWS = 7
INNER_COLS = GRID_COLS - 1  # 9
INNER_ROWS = GRID_ROWS - 1  # 6

# 8x8 stratified subpixel coverage quadrature covering [-0.5, +0.5]^2 (step 0.125 px)
_SUB8 = tuple((i + 0.5) / 8.0 - 0.5 for i in range(8))
_OFFSETS_8X8 = tuple((dx, dy) for dy in _SUB8 for dx in _SUB8)


def _validate_cam(cam: dict[str, Any]) -> tuple[float, float, float, float, float, float, int, int]:
    required = ("fx", "fy", "cx", "cy", "d_cx", "baseline_mm", "width", "height")
    missing = [k for k in required if k not in cam]
    if missing:
        raise KeyError(f"cam missing required keys: {missing}")
    fx = float(cam["fx"])
    fy = float(cam["fy"])
    cx = float(cam["cx"])
    cy = float(cam["cy"])
    d_cx = float(cam["d_cx"])
    baseline = float(cam["baseline_mm"])
    width = int(cam["width"])
    height = int(cam["height"])
    if fx <= 0.0 or fy <= 0.0 or baseline <= 0.0 or width < 16 or height < 16:
        raise ValueError("Invalid camera parameters")
    return fx, fy, cx, cy, d_cx, baseline, width, height


def _plane_basis(normal: np.ndarray, height_mm: float, baseline_mm: float) -> tuple[np.ndarray, float, np.ndarray, np.ndarray, np.ndarray]:
    n = np.asarray(normal, dtype=np.float64).reshape(3)
    n_norm = float(np.linalg.norm(n))
    if not np.isfinite(n_norm) or n_norm < 1e-9:
        raise ValueError("normal must be a finite non-zero 3-vector")
    n = n / n_norm

    h = float(height_mm)
    if not np.isfinite(h) or h <= 0.0:
        raise ValueError(f"height_mm must be > 0, got {height_mm}")

    # Stereo rig midpoint M = (B/2, 0, 0) projected orthogonally onto n·X + h = 0
    rig_mid = np.array([0.5 * baseline_mm, 0.0, 0.0], dtype=np.float64)
    p0 = rig_mid - (float(np.dot(n, rig_mid)) + h) * n

    # Xf: camera +X projected onto plane
    ex = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    x_proj = ex - float(np.dot(ex, n)) * n
    x_norm = float(np.linalg.norm(x_proj))
    if x_norm < 1e-6:
        raise ValueError("Camera +X is nearly parallel to plane normal; Xf is undefined")
    x_f = x_proj / x_norm

    # Zf = n x Xf (points forward along the support plane)
    z_f = np.cross(n, x_f)
    z_f /= float(np.linalg.norm(z_f))
    return n, h, p0, x_f, z_f


def _project_eye(
    pts_xyz: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    d_cx: float,
    baseline: float,
    eye: int,
) -> tuple[np.ndarray, np.ndarray]:
    """Project (N, 3) points into eye (0=left, 1=right). Returns (uv, front_mask)."""
    pts = np.asarray(pts_xyz, dtype=np.float64)
    z = pts[:, 2]
    front = z > 1e-6
    z_safe = np.where(front, z, 1.0)
    x_shift = pts[:, 0] - baseline * float(eye)
    u = np.where(front, x_shift / z_safe * fx + (cx - float(eye) * d_cx), np.nan)
    v = np.where(front, pts[:, 1] / z_safe * fy + cy, np.nan)
    return np.column_stack((u, v)), front


def _clip_polygon_near_z(poly: np.ndarray, z_near: float = 1.0) -> np.ndarray:
    """Sutherland-Hodgman clip of a 3D convex polygon against Z >= z_near."""
    pts = [poly[i] for i in range(len(poly))]
    out: list[np.ndarray] = []
    n_pts = len(pts)
    for i in range(n_pts):
        a = pts[i]
        b = pts[(i + 1) % n_pts]
        a_in = float(a[2]) >= z_near
        b_in = float(b[2]) >= z_near
        if a_in:
            out.append(a)
        if a_in != b_in:
            t = (z_near - float(a[2])) / (float(b[2]) - float(a[2]))
            out.append(a + t * (b - a))
    if not out:
        return np.empty((0, 3), dtype=np.float64)
    return np.stack(out, axis=0)


def _sheet_roi(
    sheet_quad: np.ndarray,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    d_cx: float,
    baseline: float,
    width: int,
    height: int,
    eye: int,
    pad_px: int = 4,
) -> tuple[int, int, int, int] | None:
    clipped_poly = _clip_polygon_near_z(sheet_quad, z_near=1.0)
    if len(clipped_poly) < 3:
        return None
    uv, _ = _project_eye(clipped_poly, fx, fy, cx, cy, d_cx, baseline, eye)
    x0 = max(0, int(math.floor(float(np.min(uv[:, 0])))) - pad_px)
    x1 = min(width, int(math.ceil(float(np.max(uv[:, 0])))) + pad_px + 1)
    y0 = max(0, int(math.floor(float(np.min(uv[:, 1])))) - pad_px)
    y1 = min(height, int(math.ceil(float(np.max(uv[:, 1])))) + pad_px + 1)
    if x0 >= x1 or y0 >= y1:
        return None
    return x0, x1, y0, y1


def _make_low_texture_floor(rng: np.random.Generator, size: int = 256) -> np.ndarray:
    """Gentle low-texture matte workbench/floor albedo tile (tile = 500 mm)."""
    base = float(rng.uniform(0.30, 0.36))
    acc = np.zeros((size, size), dtype=np.float32)
    for grid, weight in ((48, 0.018), (16, 0.014), (6, 0.009)):
        gh = max(2, int(round(size / grid)))
        coarse = rng.standard_normal((gh, gh)).astype(np.float32)
        padded = np.pad(coarse, ((0, 1), (0, 1)), mode="wrap")
        up = cv2.resize(padded, (size + 1, size + 1), interpolation=cv2.INTER_CUBIC)[:size, :size]
        acc += np.float32(weight) * up
    pad = 4
    tex = np.pad(base + acc, ((pad, pad), (pad, pad)), mode="wrap")
    tex = cv2.GaussianBlur(tex, (0, 0), sigmaX=1.0)[pad:-pad, pad:-pad]
    return np.clip(tex, 0.16, 0.52).astype(np.float32)


def _sample_floor_albedo(
    px: np.ndarray,
    py: np.ndarray,
    pz: np.ndarray,
    p0: np.ndarray,
    x_f: np.ndarray,
    z_f: np.ndarray,
    floor_tex: np.ndarray,
    tile_mm: float = 500.0,
) -> np.ndarray:
    tex_h, tex_w = floor_tex.shape
    rx = px - np.float32(p0[0])
    ry = py - np.float32(p0[1])
    rz = pz - np.float32(p0[2])
    u_mm = rx * np.float32(x_f[0]) + ry * np.float32(x_f[1]) + rz * np.float32(x_f[2])
    v_mm = rx * np.float32(z_f[0]) + ry * np.float32(z_f[1]) + rz * np.float32(z_f[2])
    map_x = np.mod(u_mm * np.float32(tex_w / tile_mm), np.float32(tex_w)).astype(np.float32)
    map_y = np.mod(v_mm * np.float32(tex_h / tile_mm), np.float32(tex_h)).astype(np.float32)
    return cv2.remap(floor_tex, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)


def _render_eye(
    *,
    eye: int,
    fx: float,
    fy: float,
    cx: float,
    cy: float,
    d_cx: float,
    baseline: float,
    width: int,
    height: int,
    n: np.ndarray,
    h: float,
    p0: np.ndarray,
    x_f: np.ndarray,
    z_f: np.ndarray,
    sheet_center: np.ndarray,
    x_s: np.ndarray,
    z_s: np.ndarray,
    sheet_quad: np.ndarray,
    pitch_mm: float,
    floor_tex: np.ndarray,
    base_irrad: float,
    blur_sigma_px: float,
    noise_std: float,
    rng_noise: np.random.Generator,
) -> np.ndarray:
    """Render one rectified eye with analytical rays and 8x8 subpixel coverage on the sheet."""
    cx_eye = cx - float(eye) * d_cx
    o_x = baseline * float(eye)
    num_plane = -(float(n[0]) * o_x + h)
    nx, ny, nz = float(n[0]), float(n[1]), float(n[2])
    max_floor_z = 25000.0

    # Initialize with gentle distant sky/wall backdrop for above-horizon rays
    img = np.empty((height, width), dtype=np.float32)
    img[:] = np.linspace(0.46, 0.56, height, dtype=np.float32)[:, None]

    # 1. Render surrounding low-texture floor in 128-row strips (low peak memory)
    x_norm0 = (np.arange(width, dtype=np.float64) - cx_eye) / fx
    y_norm0 = (np.arange(height, dtype=np.float64) - cy) / fy
    xn32 = x_norm0.astype(np.float32)
    yn32 = y_norm0.astype(np.float32)
    scx, scy, scz = np.float32(sheet_center[0]), np.float32(sheet_center[1]), np.float32(sheet_center[2])
    inv_lamp_r2 = np.float32(1.0 / (2500.0 ** 2))
    irrad0 = np.float32(base_irrad)

    strip_rows = 128
    for r0 in range(0, height, strip_rows):
        r1 = min(height, r0 + strip_rows)
        denom = nx * x_norm0[None, :] + ny * y_norm0[r0:r1, None] + nz
        ok = denom < -1e-5
        t_val = np.where(ok, num_plane / np.where(ok, denom, -1.0), np.inf)
        hit = ok & (t_val > 1e-3) & (t_val <= max_floor_z)
        if not np.any(hit):
            continue
        z_f32 = np.where(hit, t_val, 0.0).astype(np.float32)
        px = np.float32(o_x) + z_f32 * xn32[None, :]
        py = z_f32 * yn32[r0:r1, None]
        pz = z_f32
        albedo = _sample_floor_albedo(px, py, pz, p0, x_f, z_f, floor_tex)
        dist2 = (px - scx) ** 2 + (py - scy) ** 2 + (pz - scz) ** 2
        lamp = np.float32(0.93) + np.float32(0.09) * np.exp(-dist2 * inv_lamp_r2)
        strip_out = img[r0:r1]
        strip_out[hit] = (albedo * (irrad0 * lamp))[hit]

    # 2. Exact 8x8 subpixel coverage integration inside the projected sheet ROI
    roi = _sheet_roi(sheet_quad, fx, fy, cx, cy, d_cx, baseline, width, height, eye, pad_px=4)
    if roi is not None:
        x0, x1, y0, y1 = roi
        roi_h, roi_w = y1 - y0, x1 - x0
        cov_paper = np.zeros((roi_h, roi_w), dtype=np.float32)
        cov_black = np.zeros((roi_h, roi_w), dtype=np.float32)
        cov_hit = np.zeros((roi_h, roi_w), dtype=np.float32)
        inv_samples = np.float32(1.0 / len(_OFFSETS_8X8))

        half_w = 0.5 * SHEET_WIDTH_MM
        half_d = 0.5 * SHEET_DEPTH_MM
        grid_half_w = 0.5 * GRID_COLS * pitch_mm
        grid_half_d = 0.5 * GRID_ROWS * pitch_mm
        inv_pitch = 1.0 / pitch_mm

        xs0, xs1, xs2 = float(x_s[0]), float(x_s[1]), float(x_s[2])
        zs0, zs1, zs2 = float(z_s[0]), float(z_s[1]), float(z_s[2])
        c0, c1, c2 = float(sheet_center[0]), float(sheet_center[1]), float(sheet_center[2])

        albedo_white = np.float32(0.90)
        albedo_black = np.float32(0.085)

        u_base = np.arange(x0, x1, dtype=np.float64)
        v_base = np.arange(y0, y1, dtype=np.float64)
        sky_roi = np.linspace(0.46, 0.56, height, dtype=np.float32)[y0:y1, None]

        # Sample smooth low-texture floor & lamp once at ROI pixel centers
        xn_c = x_norm0[x0:x1]
        yn_c = y_norm0[y0:y1]
        denom_c = nx * xn_c[None, :] + ny * yn_c[:, None] + nz
        ok_c = denom_c < -1e-5
        t_c = np.where(ok_c, num_plane / np.where(ok_c, denom_c, -1.0), np.inf)
        hit_c = ok_c & (t_c > 1e-3) & (t_c <= max_floor_z)
        z_c32 = np.where(hit_c, t_c, 0.0).astype(np.float32)
        px_c = np.float32(o_x) + z_c32 * xn32[None, x0:x1]
        py_c = z_c32 * yn32[y0:y1, None]
        pz_c = z_c32
        floor_alb_roi = _sample_floor_albedo(px_c, py_c, pz_c, p0, x_f, z_f, floor_tex)
        dist2_c = (px_c - scx) ** 2 + (py_c - scy) ** 2 + (pz_c - scz) ** 2
        lamp_roi = np.float32(0.93) + np.float32(0.09) * np.exp(-dist2_c * inv_lamp_r2)
        irrad_roi = irrad0 * lamp_roi

        for du, dv in _OFFSETS_8X8:
            xn = (u_base + du - cx_eye) / fx
            yn = (v_base + dv - cy) / fy
            denom = nx * xn[None, :] + ny * yn[:, None] + nz
            ok = denom < -1e-5
            t_val = np.where(ok, num_plane / np.where(ok, denom, -1.0), np.inf)
            hit = ok & (t_val > 1e-3) & (t_val <= max_floor_z)
            t_safe = np.where(hit, t_val, 0.0)

            px64 = o_x + t_safe * xn[None, :]
            py64 = t_safe * yn[:, None]
            pz64 = t_safe

            dx = px64 - c0
            dy = py64 - c1
            dz = pz64 - c2
            u_s = dx * xs0 + dy * xs1 + dz * xs2
            z_loc = dx * zs0 + dy * zs1 + dz * zs2

            on_paper = hit & (np.abs(u_s) <= half_w) & (np.abs(z_loc) <= half_d)
            in_grid = on_paper & (np.abs(u_s) < grid_half_w) & (np.abs(z_loc) < grid_half_d)

            col_idx = np.floor((u_s + grid_half_w) * inv_pitch).astype(np.int32)
            row_idx = np.floor((grid_half_d - z_loc) * inv_pitch).astype(np.int32)
            is_black = in_grid & (((row_idx + col_idx) & 1) == 0)

            cov_hit += hit
            cov_paper += on_paper
            cov_black += is_black

        cov_hit *= inv_samples
        cov_paper *= inv_samples
        cov_black *= inv_samples
        cov_white = np.maximum(np.float32(0.0), cov_paper - cov_black)
        cov_floor = np.maximum(np.float32(0.0), cov_hit - cov_paper)
        cov_sky = np.maximum(np.float32(0.0), np.float32(1.0) - cov_hit)

        plane_alb = cov_floor * floor_alb_roi + cov_white * albedo_white + cov_black * albedo_black
        img[y0:y1, x0:x1] = plane_alb * irrad_roi + cov_sky * sky_roi

    out = np.clip(img, 0.0, 1.0) * np.float32(255.0)
    if blur_sigma_px > 0.0:
        out = cv2.GaussianBlur(out, (0, 0), sigmaX=float(blur_sigma_px), borderType=cv2.BORDER_REPLICATE)
    if noise_std > 0.0:
        out = out + rng_noise.normal(0.0, float(noise_std), size=out.shape).astype(np.float32)
    return np.ascontiguousarray(np.clip(np.rint(out), 0.0, 255.0).astype(np.uint8))


def render(
    cam: dict[str, Any],
    normal: np.ndarray,
    height_mm: float,
    *,
    forward_mm: float,
    lateral_mm: float = 0.0,
    yaw_deg: float = 0.0,
    pitch_mm: float = 24.0,
    seed: int = 1,
    noise: float = 1.25,
) -> tuple[tuple[np.ndarray, np.ndarray], dict[str, Any]]:
    """Render a stereo grayscale calibration pair of a ground-resting A4 checkerboard.

    Returns:
        ((left_u8, right_u8), truth)
        where `truth` contains:
          - corners_xyz: (54, 3) float64 left-eye mm, row-major from farthest-left
          - uv_left:     (54, 2) float64 exact left projections (NaN if Z <= 0)
          - uv_right:    (54, 2) float64 exact right projections (NaN if Z <= 0)
          - clipped:     bool (True if any inner corner or sheet corner is out of bounds)
    """
    fx, fy, cx, cy, d_cx, baseline, width, height = _validate_cam(cam)
    pitch_val = float(pitch_mm)
    if not np.isfinite(pitch_val) or pitch_val <= 0.0:
        raise ValueError(f"pitch_mm must be > 0, got {pitch_mm}")
    if GRID_COLS * pitch_val > SHEET_WIDTH_MM + 1e-9 or GRID_ROWS * pitch_val > SHEET_DEPTH_MM + 1e-9:
        raise ValueError(
            f"Checkerboard {GRID_COLS}x{GRID_ROWS} with pitch_mm={pitch_val} exceeds "
            f"{SHEET_WIDTH_MM}x{SHEET_DEPTH_MM} mm sheet"
        )
    noise_val = float(noise)
    if not np.isfinite(noise_val) or noise_val < 0.0:
        raise ValueError(f"noise must be >= 0, got {noise}")

    n, h, p0, x_f, z_f = _plane_basis(normal, height_mm, baseline)

    # Sheet center and rotated sheet basis (positive yaw rotates +Xs deeper toward +Zf)
    sheet_center = p0 + float(forward_mm) * z_f + float(lateral_mm) * x_f
    yaw = math.radians(float(yaw_deg))
    c_y, s_y = math.cos(yaw), math.sin(yaw)
    x_s = c_y * x_f + s_y * z_f
    z_s = -s_y * x_f + c_y * z_f

    # Exact 9x6 = 54 inner corners: row-major from farthest row (+2.5*p*Zs), left side (-4*p*Xs)
    c_offsets = (np.arange(INNER_COLS, dtype=np.float64) - 4.0) * pitch_val  # -4p .. +4p
    r_offsets = (2.5 - np.arange(INNER_ROWS, dtype=np.float64)) * pitch_val  # +2.5p .. -2.5p
    cc, rr = np.meshgrid(c_offsets, r_offsets)  # (6, 9)
    corners_xyz = (
        sheet_center[None, :]
        + cc.reshape(-1, 1) * x_s[None, :]
        + rr.reshape(-1, 1) * z_s[None, :]
    )

    # 4 outer corners of the 297x210 mm paper sheet (CCW on plane)
    hw, hd = 0.5 * SHEET_WIDTH_MM, 0.5 * SHEET_DEPTH_MM
    sheet_quad = np.stack(
        [
            sheet_center - hw * x_s - hd * z_s,
            sheet_center + hw * x_s - hd * z_s,
            sheet_center + hw * x_s + hd * z_s,
            sheet_center - hw * x_s + hd * z_s,
        ],
        axis=0,
    )

    # Independent deterministic RNG streams for floor/lighting and each eye's sensor noise
    ss = np.random.SeedSequence(int(seed))
    rng_scene, rng_noise_l, rng_noise_r = [np.random.default_rng(c) for c in ss.spawn(3)]
    floor_tex = _make_low_texture_floor(rng_scene)

    # Overhead diffuse + directional irradiance (keeps white paper ~215, black ~20, no clipping)
    light_az = math.radians(float(rng_scene.uniform(-55.0, 55.0)))
    light_el = math.radians(float(rng_scene.uniform(52.0, 72.0)))
    light_dir = math.cos(light_el) * (math.sin(light_az) * x_f - math.cos(light_az) * z_f) + math.sin(light_el) * n
    light_dir /= float(np.linalg.norm(light_dir))
    ambient = float(rng_scene.uniform(0.36, 0.42))
    key = float(rng_scene.uniform(0.56, 0.62))
    base_irrad = ambient + key * max(0.0, float(np.dot(n, light_dir)))

    blur_sigma_px = 0.45
    left_u8 = _render_eye(
        eye=0,
        fx=fx,
        fy=fy,
        cx=cx,
        cy=cy,
        d_cx=d_cx,
        baseline=baseline,
        width=width,
        height=height,
        n=n,
        h=h,
        p0=p0,
        x_f=x_f,
        z_f=z_f,
        sheet_center=sheet_center,
        x_s=x_s,
        z_s=z_s,
        sheet_quad=sheet_quad,
        pitch_mm=pitch_val,
        floor_tex=floor_tex,
        base_irrad=base_irrad,
        blur_sigma_px=blur_sigma_px,
        noise_std=noise_val,
        rng_noise=rng_noise_l,
    )
    right_u8 = _render_eye(
        eye=1,
        fx=fx,
        fy=fy,
        cx=cx,
        cy=cy,
        d_cx=d_cx,
        baseline=baseline,
        width=width,
        height=height,
        n=n,
        h=h,
        p0=p0,
        x_f=x_f,
        z_f=z_f,
        sheet_center=sheet_center,
        x_s=x_s,
        z_s=z_s,
        sheet_quad=sheet_quad,
        pitch_mm=pitch_val,
        floor_tex=floor_tex,
        base_irrad=base_irrad,
        blur_sigma_px=blur_sigma_px,
        noise_std=noise_val,
        rng_noise=rng_noise_r,
    )

    uv_left, front_l = _project_eye(corners_xyz, fx, fy, cx, cy, d_cx, baseline, eye=0)
    uv_right, front_r = _project_eye(corners_xyz, fx, fy, cx, cy, d_cx, baseline, eye=1)

    # Check clipping against image bounds for both inner corners and outer paper corners
    sq_l, sq_fl = _project_eye(sheet_quad, fx, fy, cx, cy, d_cx, baseline, eye=0)
    sq_r, sq_fr = _project_eye(sheet_quad, fx, fy, cx, cy, d_cx, baseline, eye=1)

    def _is_clipped(uv: np.ndarray, front: np.ndarray) -> bool:
        if not bool(np.all(front)):
            return True
        return bool(
            np.any(uv[:, 0] < 0.0)
            or np.any(uv[:, 0] >= float(width))
            or np.any(uv[:, 1] < 0.0)
            or np.any(uv[:, 1] >= float(height))
        )

    corners_clipped = _is_clipped(uv_left, front_l) or _is_clipped(uv_right, front_r)
    sheet_clipped = _is_clipped(sq_l, sq_fl) or _is_clipped(sq_r, sq_fr)

    truth: dict[str, Any] = {
        "corners_xyz": corners_xyz,
        "uv_left": uv_left,
        "uv_right": uv_right,
        "clipped": bool(corners_clipped or sheet_clipped),
        "corners_clipped": bool(corners_clipped),
        "sheet_clipped": bool(sheet_clipped),
    }
    return (left_u8, right_u8), truth
