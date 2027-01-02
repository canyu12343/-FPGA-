"""Exact dual-eye pinhole ray-casting renderer with physical textures & shadows.

Renders both eyes against the exact same 3D scene (support plane + target cuboid
+ optional foreground occluder cuboid + distant backdrop) using analytical
ray-plane / ray-quad intersection.

Memory discipline:
  - Geometry-only pixel-center pass runs once per eye to produce exact float32
    depths, face IDs, silhouettes, and half-occlusion maps.
  - Anti-aliased shading accumulates one subpixel offset at a time and shades
    the floor in horizontal strips to keep peak working memory well below 150 MiB
    even at 1280x720.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np

from .geometry import CuboidModel, FaceQuad, project_points


@dataclass(frozen=True)
class RenderResult:
    left_u8: np.ndarray
    right_u8: np.ndarray
    depth_left_mm: np.ndarray       # (H, W) float32, NaN if sky
    depth_right_mm: np.ndarray      # (H, W) float32, NaN if sky
    disp_true_px: np.ndarray        # (H, W) float32, NaN if sky
    face_id_left: np.ndarray        # (H, W) int8: -1 sky, 0 floor, 1..6 box, 11..16 occluder
    face_id_right: np.ndarray       # (H, W) int8
    silhouette_left: np.ndarray     # (H, W) bool: unoccluded target silhouette
    silhouette_right: np.ndarray    # (H, W) bool
    visible_mask_left: np.ndarray   # (H, W) bool: visible target box (occluder excluded)
    visible_mask_right: np.ndarray  # (H, W) bool
    occluder_mask_left: np.ndarray  # (H, W) bool
    half_occluded_left: np.ndarray  # (H, W) bool: left hits occluded/OOB in right eye
    light_dir: np.ndarray           # (3,) float64 unit light direction


def _choose_lighting(
    rng: np.random.Generator,
    e_x_w: np.ndarray,
    e_z_w: np.ndarray,
    n_true: np.ndarray,
) -> tuple[np.ndarray, float, float]:
    """Sample realistic overhead directional key light + ambient irradiance."""
    # Place light above and mostly in front-left or front-right of the box so
    # visible vertical faces receive distinct shading and cast a clear floor shadow.
    az = math.radians(float(rng.uniform(-68.0, 68.0)))
    # Avoid dead-center azimuth so left and right visible faces have clear shading contrast
    if abs(az) < math.radians(18.0):
        az = math.copysign(math.radians(24.0), az if az != 0.0 else 1.0)
    el = math.radians(float(rng.uniform(44.0, 64.0)))
    horiz = math.sin(az) * e_x_w - math.cos(az) * e_z_w
    l_dir = math.cos(el) * horiz + math.sin(el) * n_true
    l_dir = l_dir / np.linalg.norm(l_dir)
    ambient = float(rng.uniform(0.30, 0.37))
    key = float(rng.uniform(0.64, 0.72))
    return l_dir.astype(np.float64), ambient, key


def _soft_shadow_cuboid(
    px: np.ndarray,
    py: np.ndarray,
    pz: np.ndarray,
    light_dir: np.ndarray,
    cuboid: CuboidModel,
    penumbra_rad: float = 0.045,
) -> np.ndarray:
    """Compute analytical soft shadow visibility in [0, 1] cast by `cuboid`.

    Returns 1.0 where fully lit, 0.0 in umbra, smooth transition in penumbra.
    Uses ray-OBB slab intersection in the cuboid's orthonormal frame.
    """
    cx, cy, cz = float(cuboid.center[0]), float(cuboid.center[1]), float(cuboid.center[2])
    rx = px - cx
    ry = py - cy
    rz = pz - cz

    L, W, H = cuboid.dims
    half_ext = (0.5 * H, 0.5 * L, 0.5 * W)  # matches cuboid.axes = [e_h, e_u, e_v]

    t_enter = np.full_like(px, -1e18, dtype=np.float32)
    t_exit = np.full_like(px, 1e18, dtype=np.float32)

    for k in range(3):
        ax = cuboid.axes[k]
        ax0, ax1, ax2 = float(ax[0]), float(ax[1]), float(ax[2])
        p_k = rx * ax0 + ry * ax1 + rz * ax2
        d_k = float(np.dot(light_dir, ax))
        h_k = float(half_ext[k])
        if abs(d_k) < 1e-7:
            # Ray parallel to slab: misses if outside [-h_k, h_k]
            outside = np.abs(p_k) > h_k
            t_enter = np.where(outside, 1e18, t_enter)
            t_exit = np.where(outside, -1e18, t_exit)
        else:
            inv_d = np.float32(1.0 / d_k)
            t0 = (-h_k - p_k) * inv_d
            t1 = (h_k - p_k) * inv_d
            t_lo = np.minimum(t0, t1)
            t_hi = np.maximum(t0, t1)
            t_enter = np.maximum(t_enter, t_lo)
            t_exit = np.minimum(t_exit, t_hi)

    t_start = np.maximum(t_enter, np.float32(0.5))
    gap = t_exit - t_start
    # Penumbra widens with distance along shadow ray from receiver to occluder
    penumbra = np.maximum(np.float32(1.5), np.float32(penumbra_rad) * np.maximum(t_enter, np.float32(0.0)))
    # Points where the box lies entirely behind the light ray (t_exit <= 0.5) are fully lit
    gap = np.where(t_exit <= np.float32(0.5), -penumbra, gap)
    # Smoothstep from -penumbra (lit -> 1.0) to +penumbra (shadow -> 0.0)
    u = np.clip((gap + penumbra) / (2.0 * penumbra), 0.0, 1.0)
    blocked = u * u * (3.0 - 2.0 * u)
    return (1.0 - blocked).astype(np.float32)


def _floor_contact_ao(
    px: np.ndarray,
    py: np.ndarray,
    pz: np.ndarray,
    cuboid: CuboidModel,
    strength: float = 0.20,
    falloff_mm: float = 20.0,
) -> np.ndarray:
    """Subtle world-space ambient occlusion around a cuboid's floor footprint."""
    cx, cy, cz = float(cuboid.center[0]), float(cuboid.center[1]), float(cuboid.center[2])
    rx = px - cx
    ry = py - cy
    rz = pz - cz
    au = cuboid.axes[1]
    av = cuboid.axes[2]
    u = rx * float(au[0]) + ry * float(au[1]) + rz * float(au[2])
    v = rx * float(av[0]) + ry * float(av[1]) + rz * float(av[2])
    du = np.maximum(np.abs(u) - np.float32(0.5 * cuboid.dims[0]), np.float32(0.0))
    dv = np.maximum(np.abs(v) - np.float32(0.5 * cuboid.dims[1]), np.float32(0.0))
    dist = np.hypot(du, dv)
    return (1.0 - np.float32(strength) * np.exp(-dist / np.float32(falloff_mm))).astype(np.float32)


def _face_roi(face: FaceQuad, cam: dict[str, Any], eye: int, width: int, height: int) -> tuple[int, int, int, int] | None:
    """Tight pixel ROI [x0:x1, y0:y1] enclosing projected face quad."""
    uv = project_points(face.corners, cam, eye=eye)
    x0 = max(0, int(math.floor(float(uv[:, 0].min()))) - 2)
    x1 = min(width, int(math.ceil(float(uv[:, 0].max()))) + 3)
    y0 = max(0, int(math.floor(float(uv[:, 1].min()))) - 2)
    y1 = min(height, int(math.ceil(float(uv[:, 1].max()))) + 3)
    if x0 >= x1 or y0 >= y1:
        return None
    return x0, x1, y0, y1


def _intersect_cuboid_geometry(
    cuboid: CuboidModel,
    cam: dict[str, Any],
    eye: int,
    x_norm: np.ndarray,
    y_norm: np.ndarray,
    z_buf: np.ndarray,
    face_id_buf: np.ndarray,
    s_buf: np.ndarray | None = None,
    w_buf: np.ndarray | None = None,
    hit_mask_out: np.ndarray | None = None,
) -> None:
    """Exact ray-quad intersection for all front-facing faces of a cuboid."""
    height, width = z_buf.shape
    o_x = float(cam["baseline_mm"]) * float(eye)
    o_eye = np.array([o_x, 0.0, 0.0], dtype=np.float64)

    for f in cuboid.faces:
        # Front-face test: (O_eye - p0) · normal > 0  <=>  (p0 - O_eye) · normal < 0
        num = float(np.dot(f.normal, f.origin - o_eye))
        if num >= -1e-6:
            continue
        roi = _face_roi(f, cam, eye, width, height)
        if roi is None:
            continue
        x0, x1, y0, y1 = roi
        xn = x_norm[x0:x1]
        yn = y_norm[y0:y1]

        nx, ny, nz = float(f.normal[0]), float(f.normal[1]), float(f.normal[2])
        denom = nx * xn[None, :] + ny * yn[:, None] + nz
        valid = denom < -1e-9
        if not np.any(valid):
            continue

        t = np.where(valid, num / np.where(valid, denom, -1.0), np.inf)
        t_safe = np.where(valid, t, 0.0)
        # 3D hit point relative to face origin p0
        rx = o_x + t_safe * xn[None, :] - float(f.origin[0])
        ry = t_safe * yn[:, None] - float(f.origin[1])
        rz = t_safe - float(f.origin[2])

        inv_l1 = 1.0 / f.len1_sq
        inv_l2 = 1.0 / f.len2_sq
        s = (rx * float(f.e1[0]) + ry * float(f.e1[1]) + rz * float(f.e1[2])) * inv_l1
        w = (rx * float(f.e2[0]) + ry * float(f.e2[1]) + rz * float(f.e2[2])) * inv_l2

        inside_face = valid & (s >= 0.0) & (s <= 1.0) & (w >= 0.0) & (w <= 1.0) & (t > 1e-3)
        if hit_mask_out is not None:
            hit_mask_out[y0:y1, x0:x1] |= inside_face

        z_roi = z_buf[y0:y1, x0:x1]
        closer = inside_face & (t < z_roi)
        if not np.any(closer):
            continue

        z_roi[closer] = t[closer]
        face_id_buf[y0:y1, x0:x1][closer] = np.int8(f.face_id)
        if s_buf is not None:
            s_buf[y0:y1, x0:x1][closer] = s[closer].astype(np.float32)
        if w_buf is not None:
            w_buf[y0:y1, x0:x1][closer] = w[closer].astype(np.float32)


def _trace_geometry_pass(
    cam: dict[str, Any],
    eye: int,
    n_true: np.ndarray,
    h_true: float,
    target: CuboidModel,
    occluder: CuboidModel | None,
    max_floor_z: float = 18000.0,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Exact float64 pixel-center ray intersection returning (depth_f32, face_id_i8, target_sil_bool)."""
    width, height = int(cam["width"]), int(cam["height"])
    cx_eye = float(cam["cx"]) - float(eye) * float(cam["d_cx"])
    cy = float(cam["cy"])
    fx = float(cam["fx"])
    fy = float(cam["fy"])
    o_x = float(cam["baseline_mm"]) * float(eye)

    x_norm = (np.arange(width, dtype=np.float64) - cx_eye) / fx
    y_norm = (np.arange(height, dtype=np.float64) - cy) / fy

    # 1. Floor intersection: n · (O + t*d) + h = 0  =>  t = -(n·O + h) / (n·d)
    num_floor = -(float(n_true[0]) * o_x + float(h_true))
    denom_floor = float(n_true[0]) * x_norm[None, :] + float(n_true[1]) * y_norm[:, None] + float(n_true[2])
    floor_ok = denom_floor < -1e-5
    t_floor = np.where(floor_ok, num_floor / np.where(floor_ok, denom_floor, -1.0), np.inf)
    floor_hit = floor_ok & (t_floor > 1e-3) & (t_floor <= max_floor_z)

    z_buf = np.where(floor_hit, t_floor, np.inf)
    face_id = np.where(floor_hit, np.int8(0), np.int8(-1))
    target_sil = np.zeros((height, width), dtype=bool)

    # 2. Target cuboid (exact float64 intersection; record unoccluded silhouette)
    _intersect_cuboid_geometry(
        target, cam, eye, x_norm, y_norm, z_buf, face_id, hit_mask_out=target_sil
    )
    # 3. Foreground occluder cuboid if enabled
    if occluder is not None:
        _intersect_cuboid_geometry(occluder, cam, eye, x_norm, y_norm, z_buf, face_id)

    depth_f32 = np.where(np.isfinite(z_buf), z_buf, np.nan).astype(np.float32)
    return depth_f32, face_id, target_sil


def _shade_single_sample(
    cam: dict[str, Any],
    eye: int,
    du: float,
    dv: float,
    n_true: np.ndarray,
    h_true: float,
    e_x_w: np.ndarray,
    e_z_w: np.ndarray,
    target: CuboidModel,
    occluder: CuboidModel | None,
    floor_tex: np.ndarray,
    box_textures: dict[str, np.ndarray],
    occ_textures: dict[str, np.ndarray] | None,
    light_dir: np.ndarray,
    ambient: float,
    key: float,
    floor_tile_mm: float = 400.0,
    max_floor_z: float = 18000.0,
) -> np.ndarray:
    """Render one exact subpixel-offset radiance pass in float32 [0, 255]."""
    width, height = int(cam["width"]), int(cam["height"])
    cx_eye = float(cam["cx"]) - float(eye) * float(cam["d_cx"])
    cy = float(cam["cy"])
    fx = float(cam["fx"])
    fy = float(cam["fy"])
    o_x = float(cam["baseline_mm"]) * float(eye)

    x_norm = (np.arange(width, dtype=np.float64) + float(du) - cx_eye) / fx
    y_norm = (np.arange(height, dtype=np.float64) + float(dv) - cy) / fy

    # 1. Floor intersection
    num_floor = -(float(n_true[0]) * o_x + float(h_true))
    denom_floor = float(n_true[0]) * x_norm[None, :] + float(n_true[1]) * y_norm[:, None] + float(n_true[2])
    floor_ok = denom_floor < -1e-5
    t_floor = np.where(floor_ok, num_floor / np.where(floor_ok, denom_floor, -1.0), np.inf)
    floor_hit = floor_ok & (t_floor > 1e-3) & (t_floor <= max_floor_z)

    z_buf = np.where(floor_hit, t_floor, np.inf)
    face_id = np.where(floor_hit, np.int8(0), np.int8(-1))
    s_buf = np.zeros((height, width), dtype=np.float32)
    w_buf = np.zeros((height, width), dtype=np.float32)

    # 2. Target & occluder cuboids
    _intersect_cuboid_geometry(target, cam, eye, x_norm, y_norm, z_buf, face_id, s_buf, w_buf)
    if occluder is not None:
        _intersect_cuboid_geometry(occluder, cam, eye, x_norm, y_norm, z_buf, face_id, s_buf, w_buf)

    radiance = np.empty((height, width), dtype=np.float32)
    # Mild smooth distant backdrop for any above-horizon pixels
    sky_grad = np.linspace(0.56, 0.70, height, dtype=np.float32)[:, None]
    radiance[:] = sky_grad

    # 3. Shade floor in horizontal strips to keep peak memory tiny
    floor_n_dot_l = max(0.0, float(np.dot(n_true, light_dir)))
    tex_h, tex_w = floor_tex.shape
    scale_u = float(tex_w) / float(floor_tile_mm)
    scale_v = float(tex_h) / float(floor_tile_mm)
    bot_center = target.center - 0.5 * target.dims[2] * n_true
    bcx, bcy, bcz = float(bot_center[0]), float(bot_center[1]), float(bot_center[2])

    strip_rows = 160
    xn32 = x_norm.astype(np.float32)
    yn32 = y_norm.astype(np.float32)
    ex0, ex1, ex2 = float(e_x_w[0]), float(e_x_w[1]), float(e_x_w[2])
    ez0, ez1, ez2 = float(e_z_w[0]), float(e_z_w[1]), float(e_z_w[2])

    for r0 in range(0, height, strip_rows):
        r1 = min(height, r0 + strip_rows)
        fid_s = face_id[r0:r1]
        is_floor = fid_s == 0
        if not np.any(is_floor):
            continue
        z_s = np.where(is_floor, z_buf[r0:r1], 0.0).astype(np.float32)
        px = np.float32(o_x) + z_s * xn32[None, :]
        py = z_s * yn32[r0:r1, None]
        pz = z_s

        # World floor UV coordinates relative to camera-plane floor reference
        u_mm = (px - bcx) * ex0 + (py - bcy) * ex1 + (pz - bcz) * ex2
        v_mm = (px - bcx) * ez0 + (py - bcy) * ez1 + (pz - bcz) * ez2

        map_x = np.mod(u_mm * scale_u, float(tex_w)).astype(np.float32)
        map_y = np.mod(v_mm * scale_v, float(tex_h)).astype(np.float32)
        albedo = cv2.remap(floor_tex, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)

        # Analytical soft cast shadows + contact ambient occlusion
        vis = _soft_shadow_cuboid(px, py, pz, light_dir, target)
        ao = _floor_contact_ao(px, py, pz, target)
        if occluder is not None:
            vis *= _soft_shadow_cuboid(px, py, pz, light_dir, occluder)
            ao *= _floor_contact_ao(px, py, pz, occluder, strength=0.16, falloff_mm=16.0)

        # Gentle overhead lamp spatial falloff (world-space, identical in both eyes)
        dist2 = (px - bcx) ** 2 + (py - bcy) ** 2 + (pz - bcz) ** 2
        lamp_falloff = np.float32(0.90) + np.float32(0.14) * np.exp(-dist2 / np.float32(2200.0 ** 2))

        irrad = (np.float32(ambient) * ao + np.float32(key * floor_n_dot_l) * vis) * lamp_falloff
        rad_s = radiance[r0:r1]
        rad_s[is_floor] = (albedo * irrad)[is_floor]

    # 4. Shade visible faces of target box and occluder
    cuboid_jobs: list[tuple[CuboidModel, dict[str, np.ndarray], CuboidModel | None]] = [
        (target, box_textures, occluder)
    ]
    if occluder is not None and occ_textures is not None:
        cuboid_jobs.append((occluder, occ_textures, target))

    for cub, tex_map, other_cub in cuboid_jobs:
        for f in cub.faces:
            roi = _face_roi(f, cam, eye, width, height)
            if roi is None:
                continue
            x0, x1, y0, y1 = roi
            mask = face_id[y0:y1, x0:x1] == np.int8(f.face_id)
            if not np.any(mask):
                continue

            tex = tex_map[f.name]
            th, tw = tex.shape
            s_roi = s_buf[y0:y1, x0:x1]
            w_roi = w_buf[y0:y1, x0:x1]
            map_x = (s_roi * np.float32(tw - 1)).astype(np.float32)
            # Flip vertical axis on side faces so printed text reads upright (w=1 -> y=0)
            if f.name in ("top", "bottom"):
                map_y = (w_roi * np.float32(th - 1)).astype(np.float32)
            else:
                map_y = ((np.float32(1.0) - w_roi) * np.float32(th - 1)).astype(np.float32)
            albedo = cv2.remap(tex, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT_101)

            n_dot_l = max(0.0, float(np.dot(f.normal, light_dir)))
            # Subtle vertical ambient gradient (slightly brighter near top, gentle bounce near floor)
            z_roi = z_buf[y0:y1, x0:x1].astype(np.float32)
            px = np.float32(o_x) + z_roi * xn32[None, x0:x1]
            py = z_roi * yn32[y0:y1, None]
            pz = z_roi

            # Height above floor for gentle contact darkening at box base
            h_above = (
                px * float(n_true[0]) + py * float(n_true[1]) + pz * float(n_true[2]) + np.float32(h_true)
            )
            base_ao = np.float32(1.0) - np.float32(0.08) * np.exp(-np.maximum(h_above, 0.0) / np.float32(18.0))

            vis = np.ones_like(albedo, dtype=np.float32)
            if other_cub is not None and n_dot_l > 1e-4:
                vis = _soft_shadow_cuboid(px, py, pz, light_dir, other_cub, penumbra_rad=0.035)

            irrad = np.float32(ambient) * base_ao + np.float32(key * n_dot_l) * vis
            rad_roi = radiance[y0:y1, x0:x1]
            rad_roi[mask] = (albedo * irrad)[mask]

    return (np.clip(radiance, 0.0, 1.0) * np.float32(255.0)).astype(np.float32)


def _compute_half_occlusion(
    depth_left: np.ndarray,
    depth_right: np.ndarray,
    cam_true: dict[str, Any],
) -> tuple[np.ndarray, np.ndarray]:
    """Compute exact true disparity in left eye and half-occlusion mask against right depth buffer."""
    height, width = depth_left.shape
    fx = float(cam_true["fx"])
    B = float(cam_true["baseline_mm"])
    d_cx = float(cam_true["d_cx"])

    finite_l = np.isfinite(depth_left) & (depth_left > 1e-3)
    disp_true = np.full((height, width), np.nan, dtype=np.float32)
    z_safe = np.where(finite_l, depth_left, 1.0).astype(np.float64)
    d_val = fx * B / z_safe + d_cx
    disp_true[finite_l] = d_val[finite_l].astype(np.float32)

    u_grid = np.arange(width, dtype=np.float64)[None, :]
    u_r = u_grid - d_val
    oob = (~finite_l) | (u_r < 0.0) | (u_r > float(width - 1))

    u0 = np.clip(np.floor(u_r), 0, width - 1).astype(np.int32)
    u1 = np.clip(u0 + 1, 0, width - 1).astype(np.int32)
    y_idx = np.arange(height, dtype=np.int32)[:, None]

    zr0 = depth_right[y_idx, u0]
    zr1 = depth_right[y_idx, u1]
    # Take minimum depth of the two neighboring right-eye samples; NaN treated as +inf
    zr0_s = np.where(np.isfinite(zr0), zr0, np.inf)
    zr1_s = np.where(np.isfinite(zr1), zr1, np.inf)
    zr_min = np.minimum(zr0_s, zr1_s)

    tol = np.maximum(2.5, 0.005 * z_safe)
    occluded = finite_l & (oob | (zr_min < z_safe - tol))
    return disp_true, occluded


def _apply_optics_and_sensor(
    img_f32: np.ndarray,
    depth_f32: np.ndarray,
    focus_z_mm: float,
    blur_sigma_px: float,
    dof_strength: float,
    sensor_noise_std: float,
    rng: np.random.Generator,
) -> np.ndarray:
    """Apply finite optical PSF / subtle defocus blur and sensor noise, then quantize to uint8."""
    out = img_f32
    if blur_sigma_px > 0.0:
        out = cv2.GaussianBlur(out, (0, 0), sigmaX=float(blur_sigma_px), borderType=cv2.BORDER_REPLICATE)
    if dof_strength > 0.0 and focus_z_mm > 1.0:
        far_blur = cv2.GaussianBlur(out, (0, 0), sigmaX=max(1.2, float(blur_sigma_px) * 2.4), borderType=cv2.BORDER_REPLICATE)
        z_safe = np.where(np.isfinite(depth_f32), np.maximum(depth_f32, 50.0), focus_z_mm * 4.0)
        coc = np.clip(float(dof_strength) * np.abs(1.0 / z_safe - 1.0 / float(focus_z_mm)) * float(focus_z_mm), 0.0, 1.0)
        out = out * (1.0 - coc) + far_blur * coc
    if sensor_noise_std > 0.0:
        out = out + rng.normal(0.0, float(sensor_noise_std), size=out.shape).astype(np.float32)
    return np.ascontiguousarray(np.clip(np.rint(out), 0.0, 255.0).astype(np.uint8))


def render_stereo_scene(
    *,
    cam_true: dict[str, Any],
    n_true: np.ndarray,
    h_true: float,
    e_x_w: np.ndarray,
    e_z_w: np.ndarray,
    target: CuboidModel,
    occluder: CuboidModel | None,
    floor_tex: np.ndarray,
    box_textures: dict[str, np.ndarray],
    occ_textures: dict[str, np.ndarray] | None,
    rng: np.random.Generator,
    aa_samples: int = 2,
    blur_sigma_px: float = 0.45,
    dof_strength: float = 0.12,
    sensor_noise_std: float = 1.0,
) -> RenderResult:
    """Render physically consistent dual-eye grayscale images and exact geometric buffers."""
    aa = int(aa_samples)
    if aa not in (1, 2, 3):
        raise ValueError(f"aa_samples must be 1, 2, or 3, got {aa}")

    light_dir, ambient, key = _choose_lighting(rng, e_x_w, e_z_w, n_true)

    if aa == 1:
        offsets = ((0.0, 0.0),)
    elif aa == 2:
        offsets = ((-0.25, -0.25), (0.25, -0.25), (-0.25, 0.25), (0.25, 0.25))
    else:
        step = 1.0 / 3.0
        vals = (-step, 0.0, step)
        offsets = tuple((dx, dy) for dy in vals for dx in vals)

    # Exact center-ray geometry for both eyes
    depth_l, fid_l, sil_l = _trace_geometry_pass(cam_true, 0, n_true, h_true, target, occluder)
    depth_r, fid_r, sil_r = _trace_geometry_pass(cam_true, 1, n_true, h_true, target, occluder)

    disp_true, half_occ_l = _compute_half_occlusion(depth_l, depth_r, cam_true)

    # Shaded radiance passes with supersampling
    width, height = int(cam_true["width"]), int(cam_true["height"])
    focus_z = float(target.center[2])
    eyes_u8: list[np.ndarray] = []

    for eye, depth_eye in ((0, depth_l), (1, depth_r)):
        acc = np.zeros((height, width), dtype=np.float32)
        inv_n = np.float32(1.0 / len(offsets))
        for du, dv in offsets:
            acc += inv_n * _shade_single_sample(
                cam=cam_true,
                eye=eye,
                du=du,
                dv=dv,
                n_true=n_true,
                h_true=h_true,
                e_x_w=e_x_w,
                e_z_w=e_z_w,
                target=target,
                occluder=occluder,
                floor_tex=floor_tex,
                box_textures=box_textures,
                occ_textures=occ_textures,
                light_dir=light_dir,
                ambient=ambient,
                key=key,
            )
        img_u8 = _apply_optics_and_sensor(
            acc,
            depth_eye,
            focus_z_mm=focus_z,
            blur_sigma_px=blur_sigma_px,
            dof_strength=dof_strength,
            sensor_noise_std=sensor_noise_std,
            rng=rng,
        )
        eyes_u8.append(img_u8)

    vis_l = (fid_l >= 1) & (fid_l <= 6)
    vis_r = (fid_r >= 1) & (fid_r <= 6)
    occ_l = (fid_l >= 11) & (fid_l <= 16)

    return RenderResult(
        left_u8=eyes_u8[0],
        right_u8=eyes_u8[1],
        depth_left_mm=depth_l,
        depth_right_mm=depth_r,
        disp_true_px=disp_true,
        face_id_left=fid_l,
        face_id_right=fid_r,
        silhouette_left=sil_l,
        silhouette_right=sil_r,
        visible_mask_left=vis_l,
        visible_mask_right=vis_r,
        occluder_mask_left=occ_l,
        half_occluded_left=half_occ_l,
        light_dir=light_dir,
    )
