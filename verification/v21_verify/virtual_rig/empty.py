"""Pure empty-floor stereo grayscale generator matching a fixed virtual_rig camera.

Provides `empty_pair(seed, ..., **kwargs) -> (left_u8, right_u8)` accepting the
exact same named arguments as `virtual_rig.scene(...)` (including all arguments
used by `pg200/camera.py::optics`), while rendering ONLY the unoccluded,
unshadowed support plane and distant backdrop as observed by the same fixed
camera before placing the box or any foreground occluder.

No box, occluder, cast shadow, contact AO, disparity simulation, or global
monkey-patching is used.
"""

from __future__ import annotations

import math
from typing import Any

import cv2
import numpy as np

from .geometry import default_camera, support_frame, true_camera
from .render import _apply_optics_and_sensor, _choose_lighting
from .textures import make_floor_texture

__all__ = ["empty_pair"]


def _aa_offsets(aa_samples: int) -> tuple[tuple[float, float], ...]:
    aa = int(aa_samples)
    if aa == 1:
        return ((0.0, 0.0),)
    if aa == 2:
        return ((-0.25, -0.25), (0.25, -0.25), (-0.25, 0.25), (0.25, 0.25))
    if aa == 3:
        step = 1.0 / 3.0
        vals = (-step, 0.0, step)
        return tuple((dx, dy) for dy in vals for dx in vals)
    raise ValueError(f"aa_samples must be 1, 2, or 3, got {aa}")


def _trace_floor_depth(
    cam: dict[str, Any],
    eye: int,
    n_true: np.ndarray,
    h_true: float,
    max_floor_z: float = 18000.0,
) -> np.ndarray:
    """Exact pixel-center floor depth buffer (float32, NaN above horizon / beyond max_floor_z)."""
    width, height = int(cam["width"]), int(cam["height"])
    cx_eye = float(cam["cx"]) - float(eye) * float(cam["d_cx"])
    cy = float(cam["cy"])
    fx = float(cam["fx"])
    fy = float(cam["fy"])
    o_x = float(cam["baseline_mm"]) * float(eye)

    x_norm = (np.arange(width, dtype=np.float64) - cx_eye) / fx
    y_norm = (np.arange(height, dtype=np.float64) - cy) / fy

    num_floor = -(float(n_true[0]) * o_x + float(h_true))
    denom_floor = (
        float(n_true[0]) * x_norm[None, :]
        + float(n_true[1]) * y_norm[:, None]
        + float(n_true[2])
    )
    floor_ok = denom_floor < -1e-5
    t_floor = np.where(floor_ok, num_floor / np.where(floor_ok, denom_floor, -1.0), np.inf)
    floor_hit = floor_ok & (t_floor > 1e-3) & (t_floor <= max_floor_z)
    return np.where(floor_hit, t_floor, np.nan).astype(np.float32)


def _shade_empty_floor_sample(
    *,
    cam: dict[str, Any],
    eye: int,
    du: float,
    dv: float,
    n_true: np.ndarray,
    h_true: float,
    e_x_w: np.ndarray,
    e_z_w: np.ndarray,
    floor_origin: np.ndarray,
    floor_tex: np.ndarray,
    light_dir: np.ndarray,
    ambient: float,
    key: float,
    floor_tile_mm: float = 400.0,
    max_floor_z: float = 18000.0,
) -> np.ndarray:
    """Render one subpixel-offset empty-floor radiance pass in float32 [0, 255]."""
    width, height = int(cam["width"]), int(cam["height"])
    cx_eye = float(cam["cx"]) - float(eye) * float(cam["d_cx"])
    cy = float(cam["cy"])
    fx = float(cam["fx"])
    fy = float(cam["fy"])
    o_x = float(cam["baseline_mm"]) * float(eye)

    x_norm = (np.arange(width, dtype=np.float64) + float(du) - cx_eye) / fx
    y_norm = (np.arange(height, dtype=np.float64) + float(dv) - cy) / fy

    num_floor = -(float(n_true[0]) * o_x + float(h_true))
    radiance = np.empty((height, width), dtype=np.float32)
    sky_grad = np.linspace(0.56, 0.70, height, dtype=np.float32)[:, None]
    radiance[:] = sky_grad

    floor_n_dot_l = max(0.0, float(np.dot(n_true, light_dir)))
    base_irrad = np.float32(ambient + key * floor_n_dot_l)
    tex_h, tex_w = floor_tex.shape
    scale_u = float(tex_w) / float(floor_tile_mm)
    scale_v = float(tex_h) / float(floor_tile_mm)

    bcx, bcy, bcz = float(floor_origin[0]), float(floor_origin[1]), float(floor_origin[2])
    ex0, ex1, ex2 = float(e_x_w[0]), float(e_x_w[1]), float(e_x_w[2])
    ez0, ez1, ez2 = float(e_z_w[0]), float(e_z_w[1]), float(e_z_w[2])
    nx, ny, nz = float(n_true[0]), float(n_true[1]), float(n_true[2])

    xn32 = x_norm.astype(np.float32)
    yn32 = y_norm.astype(np.float32)
    inv_lamp_r2 = np.float32(1.0 / (2200.0 ** 2))

    strip_rows = 160
    for r0 in range(0, height, strip_rows):
        r1 = min(height, r0 + strip_rows)
        denom = nx * x_norm[None, :] + ny * y_norm[r0:r1, None] + nz
        floor_ok = denom < -1e-5
        t_floor = np.where(floor_ok, num_floor / np.where(floor_ok, denom, -1.0), np.inf)
        is_floor = floor_ok & (t_floor > 1e-3) & (t_floor <= max_floor_z)
        if not np.any(is_floor):
            continue

        z_s = np.where(is_floor, t_floor, 0.0).astype(np.float32)
        px = np.float32(o_x) + z_s * xn32[None, :]
        py = z_s * yn32[r0:r1, None]
        pz = z_s

        u_mm = (px - bcx) * ex0 + (py - bcy) * ex1 + (pz - bcz) * ex2
        v_mm = (px - bcx) * ez0 + (py - bcy) * ez1 + (pz - bcz) * ez2

        map_x = np.mod(u_mm * scale_u, float(tex_w)).astype(np.float32)
        map_y = np.mod(v_mm * scale_v, float(tex_h)).astype(np.float32)
        albedo = cv2.remap(floor_tex, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)

        dist2 = (px - bcx) ** 2 + (py - bcy) ** 2 + (pz - bcz) ** 2
        lamp_falloff = np.float32(0.90) + np.float32(0.14) * np.exp(-dist2 * inv_lamp_r2)

        rad_s = radiance[r0:r1]
        rad_s[is_floor] = (albedo * (base_irrad * lamp_falloff))[is_floor]

    return (np.clip(radiance, 0.0, 1.0) * np.float32(255.0)).astype(np.float32)


def empty_pair(
    seed: int,
    *,
    width: int = 640,
    distance_mm: float = 1000.0,
    yaw_deg: float = 34.0,
    dims_mm: tuple[float, float, float] = (270.0, 138.0, 180.0),
    material: str = "print",
    bias_px: float = 0.0,
    scale_error: float = 0.0,
    occlusion: bool = False,
    height: int | None = None,
    baseline_mm: float = 85.0,
    fx: float | None = None,
    fy: float | None = None,
    d_cx: float | None = None,
    pitch_deg: float = 32.0,
    roll_deg: float = 0.0,
    aim_offset_deg: tuple[float, float] = (0.0, 0.0),
    aa_samples: int = 2,
    blur_sigma_px: float = 0.45,
    dof_strength: float = 0.12,
    sensor_noise_std: float = 1.0,
    plane_angle_noise_deg: float = 0.35,
    plane_h_noise_mm: float = 1.5,
    q6_noise: bool = True,
    q6_config: Any = None,
    q6_correlated_bias: bool | None = None,
    q6_pixel_noise: bool | None = None,
    q6_boundary_contamination: bool | None = None,
    q6_half_occlusion: bool | None = None,
    q6_random_dropout: bool | None = None,
) -> tuple[np.ndarray, np.ndarray]:
    """Render an empty-floor stereo grayscale pair matching `scene(seed, ...)` before placing objects.

    Signature matches `virtual_rig.scene` (and `pg200/camera.py::optics`) exactly.
    Target-only parameters (`yaw_deg`, `material`, `occlusion`, `bias_px`,
    `plane_*`, `q6_*`, and horizontal box extents `dims_mm[:2]`) are accepted
    for interface parity and do not affect the rendered empty floor.

    Note: `distance_mm`, `dims_mm[2]`, `pitch_deg`, `roll_deg`, and
    `aim_offset_deg` determine the fixed camera height `h_true`, floor texture
    reference origin, and focus distance `focus_z` identically to `scene(...)`.

    Returns:
        (left_u8, right_u8): tuple of two (H, W) uint8 C-contiguous arrays.
    """
    # Unused target/Q6/plane-noise parameters accepted for exact signature parity
    _ = (
        yaw_deg,
        bias_px,
        occlusion,
        plane_angle_noise_deg,
        plane_h_noise_mm,
        q6_noise,
        q6_config,
        q6_correlated_bias,
        q6_pixel_noise,
        q6_boundary_contamination,
        q6_half_occlusion,
        q6_random_dropout,
    )
    if material not in ("print", "white"):
        raise ValueError(f"Unsupported material={material!r}; expected 'print' or 'white'")
    distance_val = float(distance_mm)
    if distance_val <= 0.0:
        raise ValueError(f"distance_mm must be > 0, got {distance_mm}")
    if len(dims_mm) != 3 or min(float(v) for v in dims_mm) <= 0.0:
        raise ValueError(f"dims_mm must be 3 strictly positive values, got {dims_mm}")

    offsets = _aa_offsets(aa_samples)

    # Identical RNG stream partitioning as `scene(seed, ...)` so floor texture
    # (`rng_tex`) and lighting (`rng_render`) match bit-for-bit.
    ss = np.random.SeedSequence(int(seed))
    children = ss.spawn(5)
    rng_tex = np.random.default_rng(children[0])
    rng_render = np.random.default_rng(children[2])

    cam_nom = default_camera(
        width=width,
        height=height,
        baseline_mm=baseline_mm,
        fx=fx,
        fy=fy,
        d_cx=d_cx,
    )
    cam_true = true_camera(cam_nom, scale_error=scale_error)

    # Replicate exact support-plane geometry from `build_scene_geometry` without creating any cuboid
    e_x_w, e_z_w, n_true = support_frame(pitch_deg=pitch_deg, roll_deg=roll_deg)
    ax = math.radians(float(aim_offset_deg[0]))
    ay = math.radians(float(aim_offset_deg[1]))
    ray_dir = np.array([math.tan(ax), math.tan(ay), 1.0], dtype=np.float64)
    ray_dir /= np.linalg.norm(ray_dir)
    rig_mid = np.array([0.5 * float(cam_true["baseline_mm"]), 0.0, 0.0], dtype=np.float64)
    focus_center = rig_mid + distance_val * ray_dir
    floor_origin = focus_center - 0.5 * float(dims_mm[2]) * n_true
    h_true = float(-np.dot(n_true, floor_origin))
    if h_true <= 1.0:
        raise ValueError(
            f"Camera optical center is not above support plane (h_true={h_true:.1f} mm); "
            "increase pitch_deg or distance_mm"
        )

    floor_tex = make_floor_texture(rng_tex)
    light_dir, ambient, key = _choose_lighting(rng_render, e_x_w, e_z_w, n_true)

    width_px, height_px = int(cam_true["width"]), int(cam_true["height"])
    focus_z = float(focus_center[2])
    inv_n = np.float32(1.0 / len(offsets))

    eyes_u8: list[np.ndarray] = []
    for eye in (0, 1):
        depth_eye = _trace_floor_depth(cam_true, eye, n_true, h_true)
        acc = np.zeros((height_px, width_px), dtype=np.float32)
        for du, dv in offsets:
            acc += inv_n * _shade_empty_floor_sample(
                cam=cam_true,
                eye=eye,
                du=du,
                dv=dv,
                n_true=n_true,
                h_true=h_true,
                e_x_w=e_x_w,
                e_z_w=e_z_w,
                floor_origin=floor_origin,
                floor_tex=floor_tex,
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
            rng=rng_render,
        )
        eyes_u8.append(np.ascontiguousarray(img_u8, dtype=np.uint8))

    return (eyes_u8[0], eyes_u8[1])
