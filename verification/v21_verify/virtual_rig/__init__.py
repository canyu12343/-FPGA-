"""OmniStereo V21 standalone synthetic dual-eye cuboid virtual test rig.

Public entry point:
    scene(
        seed: int,
        *,
        width=640,
        distance_mm=1000.,
        yaw_deg=34.,
        dims_mm=(270., 138., 180.),
        material='print',
        bias_px=0.,
        scale_error=0.,
        occlusion=False,
        ...
    ) -> (obs, truth)

Strict separation contract:
  - `obs` contains ONLY: `cam`, `eyes`, `q`, `valid`, `n`, `h`.
  - No ground-truth fields ever leak into `obs`.
  - Evaluation masks / silhouettes, exact corners, true camera/plane, and
    diagnostics are placed exclusively in `truth`.
"""

from __future__ import annotations

from dataclasses import replace
from typing import Any

import numpy as np

from .disparity import Q6NoiseConfig, simulate_q6
from .geometry import (
    build_occluder,
    build_scene_geometry,
    default_camera,
    face_visibility_summary,
    perturb_support_plane,
    project_points,
    true_camera,
)
from .render import render_stereo_scene
from .textures import make_box_face_textures, make_floor_texture, make_occluder_textures

__all__ = [
    "scene",
    "default_camera",
    "project_points",
    "Q6NoiseConfig",
]


def _resolve_q6_config(
    q6_noise: bool,
    q6_config: Q6NoiseConfig | None,
    q6_correlated_bias: bool | None,
    q6_pixel_noise: bool | None,
    q6_boundary_contamination: bool | None,
    q6_half_occlusion: bool | None,
    q6_random_dropout: bool | None,
) -> Q6NoiseConfig:
    if q6_config is not None:
        cfg = q6_config
    elif not q6_noise:
        cfg = Q6NoiseConfig.zero_noise()
    else:
        cfg = Q6NoiseConfig()

    overrides: dict[str, Any] = {}
    if q6_correlated_bias is not None:
        overrides["correlated_bias"] = bool(q6_correlated_bias)
    if q6_pixel_noise is not None:
        overrides["pixel_noise"] = bool(q6_pixel_noise)
    if q6_boundary_contamination is not None:
        overrides["boundary_contamination"] = bool(q6_boundary_contamination)
    if q6_half_occlusion is not None:
        overrides["half_occlusion"] = bool(q6_half_occlusion)
    if q6_random_dropout is not None:
        overrides["random_dropout"] = bool(q6_random_dropout)

    if overrides:
        if any(overrides.values()):
            overrides.setdefault("enabled", True)
        cfg = replace(cfg, **overrides)
    return cfg


def scene(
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
    # Extended optional controls (all backward-compatible with required contract)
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
    q6_config: Q6NoiseConfig | None = None,
    q6_correlated_bias: bool | None = None,
    q6_pixel_noise: bool | None = None,
    q6_boundary_contamination: bool | None = None,
    q6_half_occlusion: bool | None = None,
    q6_random_dropout: bool | None = None,
) -> tuple[dict[str, Any], dict[str, Any]]:
    """Synthesize one deterministic dual-eye cuboid scene with controllable errors.

    Returns:
      obs: dict with EXACT keys {'cam', 'eyes', 'q', 'valid', 'n', 'h'}.
      truth: dict with exact 3D corners, dims, rig_range_mm, masks/silhouettes,
             true camera & plane, and diagnostics.
    """
    seed_int = int(seed)
    # Split independent deterministic streams so toggling Q6 or plane noise does
    # not perturb scene textures or lighting for the same seed.
    ss = np.random.SeedSequence(seed_int)
    rng_tex, rng_occ, rng_render, rng_plane, rng_q6 = [
        np.random.default_rng(child) for child in ss.spawn(5)
    ]

    cam_nom = default_camera(
        width=width,
        height=height,
        baseline_mm=baseline_mm,
        fx=fx,
        fy=fy,
        d_cx=d_cx,
    )
    cam_true = true_camera(cam_nom, scale_error=scale_error)

    target, n_true, h_true, e_x_w, e_z_w = build_scene_geometry(
        distance_mm=distance_mm,
        yaw_deg=yaw_deg,
        dims_mm=dims_mm,
        cam_true=cam_true,
        pitch_deg=pitch_deg,
        roll_deg=roll_deg,
        aim_offset_deg=aim_offset_deg,
    )

    occluder = None
    occ_textures = None
    if occlusion:
        occluder = build_occluder(target, n_true, h_true, e_x_w, e_z_w, cam_true, rng_occ)
        occ_textures = make_occluder_textures(rng_occ)

    floor_tex = make_floor_texture(rng_tex)
    face_sizes = {f.name: (f.len1, f.len2) for f in target.faces}
    box_textures = make_box_face_textures(rng_tex, material=material, face_sizes_mm=face_sizes)

    rendered = render_stereo_scene(
        cam_true=cam_true,
        n_true=n_true,
        h_true=h_true,
        e_x_w=e_x_w,
        e_z_w=e_z_w,
        target=target,
        occluder=occluder,
        floor_tex=floor_tex,
        box_textures=box_textures,
        occ_textures=occ_textures,
        rng=rng_render,
        aa_samples=aa_samples,
        blur_sigma_px=blur_sigma_px,
        dof_strength=dof_strength,
        sensor_noise_std=sensor_noise_std,
    )

    cfg_q6 = _resolve_q6_config(
        q6_noise=q6_noise,
        q6_config=q6_config,
        q6_correlated_bias=q6_correlated_bias,
        q6_pixel_noise=q6_pixel_noise,
        q6_boundary_contamination=q6_boundary_contamination,
        q6_half_occlusion=q6_half_occlusion,
        q6_random_dropout=q6_random_dropout,
    )
    q_u16, valid_bool, q6_stats = simulate_q6(
        rendered.disp_true_px,
        rendered.left_u8,
        rendered.half_occluded_left,
        rng_q6,
        bias_px=bias_px,
        config=cfg_q6,
    )

    n_obs, h_obs, plane_angle_err_deg, plane_h_err_mm = perturb_support_plane(
        n_true,
        h_true,
        rng_plane,
        angle_sigma_deg=plane_angle_noise_deg,
        h_sigma_mm=plane_h_noise_mm,
    )

    # Strictly clean observation dictionary (ONLY the 6 contracted keys)
    obs: dict[str, Any] = {
        "cam": dict(cam_nom),
        "eyes": (rendered.left_u8, rendered.right_u8),
        "q": q_u16,
        "valid": valid_bool,
        "n": n_obs,
        "h": float(h_obs),
    }

    # Exact ground-truth projections and evaluation diagnostics
    w_px, h_px = int(cam_true["width"]), int(cam_true["height"])
    uv_l = project_points(target.corners, cam_true, eye=0)
    uv_r = project_points(target.corners, cam_true, eye=1)
    clipped_l = bool(
        np.any(uv_l[:, 0] < 0.0)
        or np.any(uv_l[:, 0] >= w_px)
        or np.any(uv_l[:, 1] < 0.0)
        or np.any(uv_l[:, 1] >= h_px)
    )
    clipped_r = bool(
        np.any(uv_r[:, 0] < 0.0)
        or np.any(uv_r[:, 0] >= w_px)
        or np.any(uv_r[:, 1] < 0.0)
        or np.any(uv_r[:, 1] >= h_px)
    )

    rig_mid_true = np.array([0.5 * float(cam_true["baseline_mm"]), 0.0, 0.0], dtype=np.float64)
    rig_range_mm = float(np.linalg.norm(target.center - rig_mid_true))

    vis_faces = face_visibility_summary(target, cam_true)
    for f in target.faces:
        vis_faces[f.name]["pixels_left"] = int(np.count_nonzero(rendered.face_id_left == f.face_id))
        vis_faces[f.name]["pixels_right"] = int(np.count_nonzero(rendered.face_id_right == f.face_id))

    sil_area_l = int(np.count_nonzero(rendered.silhouette_left))
    vis_area_l = int(np.count_nonzero(rendered.visible_mask_left))
    occ_frac = float(1.0 - vis_area_l / sil_area_l) if sil_area_l > 0 else 0.0
    box_valid_frac = (
        float(np.count_nonzero(valid_bool & rendered.visible_mask_left) / vis_area_l)
        if vis_area_l > 0
        else 0.0
    )

    truth: dict[str, Any] = {
        "corners": target.corners.copy(),
        "dims": target.dims,
        "rig_range_mm": rig_range_mm,
        "center_mm": target.center.copy(),
        "left_range_mm": float(np.linalg.norm(target.center)),
        "axes": target.axes.copy(),  # rows: [e_h, e_u, e_v]
        "n_true": n_true.copy(),
        "h_true": float(h_true),
        "cam_true": dict(cam_true),
        "corners_uv_left": uv_l,
        "corners_uv_right": uv_r,
        "clipped_left": clipped_l,
        "clipped_right": clipped_r,
        "clipped": bool(clipped_l or clipped_r),
        "visible_faces": vis_faces,
        "masks": {
            "silhouette_left": rendered.silhouette_left,
            "silhouette_right": rendered.silhouette_right,
            "visible_mask_left": rendered.visible_mask_left,
            "visible_mask_right": rendered.visible_mask_right,
            "face_id_left": rendered.face_id_left,
            "face_id_right": rendered.face_id_right,
            "occluder_mask_left": rendered.occluder_mask_left,
            "half_occluded_left": rendered.half_occluded_left,
        },
        "depth_left_mm": rendered.depth_left_mm,
        "disp_true_px": rendered.disp_true_px,
        "diagnostics": {
            "seed": seed_int,
            "material": material,
            "yaw_deg": float(yaw_deg),
            "pitch_deg": float(pitch_deg),
            "roll_deg": float(roll_deg),
            "aim_offset_deg": (float(aim_offset_deg[0]), float(aim_offset_deg[1])),
            "bias_px": float(bias_px),
            "scale_error": float(scale_error),
            "occlusion": bool(occlusion),
            "occlusion_fraction": occ_frac,
            "silhouette_pixels_left": sil_area_l,
            "visible_pixels_left": vis_area_l,
            "plane_angle_err_deg": float(plane_angle_err_deg),
            "plane_h_err_mm": float(plane_h_err_mm),
            "q6_valid_fraction": float(valid_bool.mean()),
            "q6_box_valid_fraction": box_valid_frac,
            "q6_stats": q6_stats,
            "occluder_corners": occluder.corners.copy() if occluder is not None else None,
            "light_dir": rendered.light_dir.copy(),
        },
    }
    return obs, truth
