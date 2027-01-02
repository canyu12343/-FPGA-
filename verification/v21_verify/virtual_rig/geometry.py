"""Camera, support-plane, and cuboid geometry for the OmniStereo V21 virtual rig.

Coordinate convention (left rectified camera frame, mm):
  +x right, +y down, +z forward.
Right optical center sits at (+baseline_mm, 0, 0).
Projection:
  u_L = fx * (X / Z) + cx
  v_L = fy * (Y / Z) + cy
  u_R = fx * ((X - baseline_mm) / Z) + (cx - d_cx)
  v_R = fy * (Y / Z) + cy
  d_true = u_L - u_R = fx * baseline_mm / Z + d_cx

Support plane:
  n · X + h = 0
where `n` is the unit normal pointing toward the camera (world UP) and
`h > 0` is the perpendicular distance in mm from the left optical center
to the plane. Points above the plane satisfy `n · X + h > 0`.

Cuboid corners (8, 3) binary indexing:
  bit 0 (+1): bottom -> top (along +n_true, length H = dims[2])
  bit 1 (+2): base axis 0 (along e_u, length L = dims[0])
  bit 2 (+4): base axis 1 (along e_v, length W = dims[1])
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

import numpy as np

BITS = np.array([1, 2, 4], dtype=np.int32)
CORNER_CODES = ((np.arange(8)[:, None] & BITS) != 0).astype(np.float64)

# 6 faces of the binary-indexed cuboid.
# Each entry: (face_id, name, c0_idx, c1_idx, c2_idx, normal_sign, axis_idx)
#   c0 -> c1 is local +s (length L_s), c0 -> c2 is local +w (length L_w)
#   axis_idx in {0: e_h (+1), 1: e_u (+2), 2: e_v (+4)}
#   outward normal = normal_sign * axis[axis_idx]
FACE_SPECS = (
    (1, "bottom", 0, 4, 2, -1.0, 0),  # z=0 (-n_true)
    (2, "top",    1, 3, 5, +1.0, 0),  # z=H (+n_true)
    (3, "u_neg",  0, 4, 1, -1.0, 1),  # u=0 (-e_u)
    (4, "u_pos",  2, 6, 3, +1.0, 1),  # u=L (+e_u)
    (5, "v_neg",  0, 2, 1, -1.0, 2),  # v=0 (-e_v)
    (6, "v_pos",  4, 6, 5, +1.0, 2),  # v=W (+e_v)
)


@dataclass(frozen=True)
class FaceQuad:
    face_id: int
    name: str
    origin: np.ndarray   # (3,) corner p0
    e1: np.ndarray       # (3,) edge vector p1 - p0
    e2: np.ndarray       # (3,) edge vector p2 - p0
    len1_sq: float
    len2_sq: float
    len1: float
    len2: float
    normal: np.ndarray   # (3,) unit outward normal
    corners: np.ndarray  # (4, 3) quad vertices [p0, p0+e1, p0+e1+e2, p0+e2]


@dataclass(frozen=True)
class CuboidModel:
    corners: np.ndarray   # (8, 3) float64
    dims: tuple[float, float, float]  # (L, W, H)
    center: np.ndarray    # (3,) float64
    axes: np.ndarray      # (3, 3) rows = [e_h, e_u, e_v], orthonormal
    faces: tuple[FaceQuad, ...]


def default_height_for_width(width: int) -> int:
    if width == 640:
        return 480
    if width == 1280:
        return 720
    if width <= 800:
        return int(round(width * 3.0 / 4.0))
    return int(round(width * 9.0 / 16.0))


def default_camera(
    width: int = 640,
    height: int | None = None,
    *,
    baseline_mm: float = 85.0,
    fx: float | None = None,
    fy: float | None = None,
    d_cx: float | None = None,
) -> dict[str, Any]:
    """Build nominal rectified stereo camera dictionary."""
    width = int(width)
    if width < 64:
        raise ValueError(f"width must be >= 64, got {width}")
    height = int(default_height_for_width(width) if height is None else height)
    if height < 48:
        raise ValueError(f"height must be >= 48, got {height}")
    if baseline_mm <= 0.0:
        raise ValueError(f"baseline_mm must be > 0, got {baseline_mm}")

    scale = width / 640.0
    fx_val = float(450.0 * scale if fx is None else fx)
    fy_val = float(fx_val if fy is None else fy)
    dcx_val = float(8.0 * scale if d_cx is None else d_cx)
    # Symmetric principal points around sensor midpoint: cx_L = W/2 + d_cx/2, cx_R = W/2 - d_cx/2
    cx_val = float(width * 0.5 + 0.5 * dcx_val)
    cy_val = float(height * 0.5)
    return {
        "fx": fx_val,
        "fy": fy_val,
        "cx": cx_val,
        "cy": cy_val,
        "d_cx": dcx_val,
        "baseline_mm": float(baseline_mm),
        "width": width,
        "height": height,
    }


def true_camera(nom_cam: dict[str, Any], scale_error: float = 0.0) -> dict[str, Any]:
    """Return actual physical stereo rig camera with baseline scale error."""
    factor = 1.0 + float(scale_error)
    if factor <= 0.1:
        raise ValueError(f"scale_error={scale_error} yields non-positive/too-small baseline")
    cam = dict(nom_cam)
    cam["baseline_mm"] = float(nom_cam["baseline_mm"]) * factor
    return cam


def project_points(points_xyz: np.ndarray, cam: dict[str, Any], eye: int = 0) -> np.ndarray:
    """Project 3D points (..., 3) in left-eye mm into eye (0=left, 1=right) pixel coords."""
    pts = np.asarray(points_xyz, dtype=np.float64)
    z = pts[..., 2:3]
    x_shift = pts[..., 0:1] - float(cam["baseline_mm"]) * float(eye)
    y_val = pts[..., 1:2]
    u = x_shift / z * float(cam["fx"]) + (float(cam["cx"]) - float(eye) * float(cam["d_cx"]))
    v = y_val / z * float(cam["fy"]) + float(cam["cy"])
    return np.concatenate([u, v], axis=-1)


def _rodrigues_x(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def _rodrigues_z(rad: float) -> np.ndarray:
    c, s = math.cos(rad), math.sin(rad)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def support_frame(pitch_deg: float = 32.0, roll_deg: float = 0.0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Return orthonormal world-floor basis (e_x_w, e_z_w, n_true) in camera coordinates.

    At roll=0, pitch>0 means camera optical axis tilts downward by pitch_deg:
      e_x_w = (1, 0, 0)                         (world horizontal right)
      e_z_w = (0, -sin(pitch), cos(pitch))      (world horizontal forward)
      n_true = (0, -cos(pitch), -sin(pitch))    (world UP, pointing toward camera)
    Notice e_x_w x e_z_w == n_true (right-handed).
    """
    pitch = math.radians(float(pitch_deg))
    roll = math.radians(float(roll_deg))
    # World basis expressed in unrolled camera coords (camera pitched down by +pitch)
    e_x = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    e_z = np.array([0.0, -math.sin(pitch), math.cos(pitch)], dtype=np.float64)
    n_up = np.array([0.0, -math.cos(pitch), -math.sin(pitch)], dtype=np.float64)
    if abs(roll) > 1e-12:
        R_roll = _rodrigues_z(-roll)
        e_x = R_roll @ e_x
        e_z = R_roll @ e_z
        n_up = R_roll @ n_up
    # Re-normalize defensively
    e_x = e_x / np.linalg.norm(e_x)
    n_up = n_up / np.linalg.norm(n_up)
    e_z = np.cross(n_up, e_x)
    e_z = e_z / np.linalg.norm(e_z)
    return e_x, e_z, n_up


def perturb_support_plane(
    n_true: np.ndarray,
    h_true: float,
    rng: np.random.Generator,
    angle_sigma_deg: float = 0.35,
    h_sigma_mm: float = 1.5,
) -> tuple[np.ndarray, float, float, float]:
    """Generate controllable noisy support-plane observation (n_obs, h_obs).

    Returns (n_obs, h_obs, angle_err_deg, h_err_mm).
    """
    n_true = np.asarray(n_true, dtype=np.float64)
    n_true = n_true / np.linalg.norm(n_true)
    if angle_sigma_deg > 0.0:
        # Pick random tangent direction orthogonal to n_true
        ref = np.array([1.0, 0.0, 0.0]) if abs(n_true[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        t1 = np.cross(n_true, ref)
        t1 /= np.linalg.norm(t1)
        t2 = np.cross(n_true, t1)
        phi = rng.uniform(0.0, 2.0 * math.pi)
        tangent = math.cos(phi) * t1 + math.sin(phi) * t2
        angle_rad = abs(float(rng.normal(0.0, math.radians(angle_sigma_deg))))
        angle_rad = min(angle_rad, math.radians(15.0))
        n_obs = math.cos(angle_rad) * n_true + math.sin(angle_rad) * tangent
        n_obs /= np.linalg.norm(n_obs)
    else:
        n_obs = n_true.copy()

    if h_sigma_mm > 0.0:
        h_err = float(rng.normal(0.0, float(h_sigma_mm)))
        h_obs = max(10.0, float(h_true) + h_err)
        h_err = h_obs - float(h_true)
    else:
        h_obs = float(h_true)
        h_err = 0.0

    cos_ang = float(np.clip(np.dot(n_obs, n_true), -1.0, 1.0))
    angle_err_deg = math.degrees(math.acos(cos_ang))
    return n_obs, h_obs, angle_err_deg, h_err


def build_cuboid_from_center(
    center: np.ndarray,
    dims_mm: tuple[float, float, float],
    e_h: np.ndarray,
    e_u: np.ndarray,
    e_v: np.ndarray,
    face_id_offset: int = 0,
) -> CuboidModel:
    """Construct an exact binary-indexed cuboid from center, dims (L, W, H), and orthonormal axes."""
    L, W, H = (float(dims_mm[0]), float(dims_mm[1]), float(dims_mm[2]))
    if min(L, W, H) <= 0.0:
        raise ValueError(f"dims_mm must be strictly positive, got {dims_mm}")
    center = np.asarray(center, dtype=np.float64)
    axes = np.stack([e_h, e_u, e_v], axis=0).astype(np.float64)
    # Corner 0 is (-0.5*H, -0.5*L, -0.5*W) from center
    c0 = center - 0.5 * H * e_h - 0.5 * L * e_u - 0.5 * W * e_v
    scaled_axes = np.stack([H * e_h, L * e_u, W * e_v], axis=0)
    corners = c0[None, :] + CORNER_CODES @ scaled_axes

    faces = []
    for fid, name, i0, i1, i2, n_sign, ax_idx in FACE_SPECS:
        p0 = corners[i0]
        e1 = corners[i1] - p0
        e2 = corners[i2] - p0
        len1_sq = float(np.dot(e1, e1))
        len2_sq = float(np.dot(e2, e2))
        normal = n_sign * axes[ax_idx]
        quad = np.stack([p0, p0 + e1, p0 + e1 + e2, p0 + e2], axis=0)
        faces.append(
            FaceQuad(
                face_id=fid + face_id_offset,
                name=name,
                origin=p0,
                e1=e1,
                e2=e2,
                len1_sq=len1_sq,
                len2_sq=len2_sq,
                len1=math.sqrt(len1_sq),
                len2=math.sqrt(len2_sq),
                normal=normal,
                corners=quad,
            )
        )
    return CuboidModel(
        corners=corners,
        dims=(L, W, H),
        center=center,
        axes=axes,
        faces=tuple(faces),
    )


def build_scene_geometry(
    *,
    distance_mm: float,
    yaw_deg: float,
    dims_mm: tuple[float, float, float],
    cam_true: dict[str, Any],
    pitch_deg: float = 32.0,
    roll_deg: float = 0.0,
    aim_offset_deg: tuple[float, float] = (0.0, 0.0),
) -> tuple[CuboidModel, np.ndarray, float, np.ndarray, np.ndarray]:
    """Place cuboid resting on support plane at exact slant range `distance_mm` from true rig midpoint.

    Returns (cuboid, n_true, h_true, e_x_w, e_z_w).
    """
    distance_mm = float(distance_mm)
    if distance_mm <= 0.0:
        raise ValueError(f"distance_mm must be > 0, got {distance_mm}")

    e_x_w, e_z_w, n_true = support_frame(pitch_deg=pitch_deg, roll_deg=roll_deg)

    # Box center direction from true stereo midpoint M_true = (B_true/2, 0, 0)
    ax = math.radians(float(aim_offset_deg[0]))
    ay = math.radians(float(aim_offset_deg[1]))
    ray_dir = np.array([math.tan(ax), math.tan(ay), 1.0], dtype=np.float64)
    ray_dir /= np.linalg.norm(ray_dir)

    rig_mid = np.array([0.5 * float(cam_true["baseline_mm"]), 0.0, 0.0], dtype=np.float64)
    center = rig_mid + distance_mm * ray_dir

    yaw = math.radians(float(yaw_deg))
    e_u = math.cos(yaw) * e_x_w + math.sin(yaw) * e_z_w
    e_v = -math.sin(yaw) * e_x_w + math.cos(yaw) * e_z_w

    cuboid = build_cuboid_from_center(center, dims_mm, n_true, e_u, e_v, face_id_offset=0)
    if float(cuboid.corners[:, 2].min()) <= 5.0:
        raise ValueError(
            f"Cuboid intersects or is too close to camera plane (min Z={cuboid.corners[:, 2].min():.1f} mm)"
        )

    # Support plane passes through bottom face: n_true · bottom_center + h_true = 0
    bottom_center = center - 0.5 * float(dims_mm[2]) * n_true
    h_true = float(-np.dot(n_true, bottom_center))
    if h_true <= 1.0:
        raise ValueError(
            f"Camera optical center is not above support plane (h_true={h_true:.1f} mm); "
            "increase pitch_deg or distance_mm"
        )
    return cuboid, n_true, h_true, e_x_w, e_z_w


def build_occluder(
    target: CuboidModel,
    n_true: np.ndarray,
    h_true: float,
    e_x_w: np.ndarray,
    e_z_w: np.ndarray,
    cam_true: dict[str, Any],
    rng: np.random.Generator,
) -> CuboidModel:
    """Place a realistic foreground occluder block resting on the support plane.

    Positioned along the line of sight between the stereo rig and one side of
    the target box so that it reliably occludes ~12-40% of the target box in
    the left eye without intersecting the target box or the camera.
    """
    L, W, H = target.dims
    rig_mid = np.array([0.5 * float(cam_true["baseline_mm"]), 0.0, 0.0], dtype=np.float64)

    side_sign = -1.0 if rng.random() < 0.5 else 1.0
    bot_center = target.center - 0.5 * H * n_true
    max_lat = 0.5 * (L * abs(np.dot(target.axes[1], e_x_w)) + W * abs(np.dot(target.axes[2], e_x_w)))
    # Anchor inside the lower-middle front side of the target box
    lat_frac = float(rng.uniform(0.28, 0.45))
    anchor = bot_center + side_sign * (lat_frac * max_lat) * e_x_w + (0.35 * H) * n_true

    # Size the occluder relative to the target box
    occ_l_width = max(55.0, min(150.0, 0.44 * max(L, W)))
    occ_w_depth = max(35.0, min(75.0, 0.28 * min(L, W)))

    # Choose physical stand-off in front of the target box along the ray from rig_mid -> anchor
    dir_vec = anchor - rig_mid
    anchor_dist = float(np.linalg.norm(dir_vec))
    min_target_z = float(target.corners[:, 2].min())
    # Keep clear of the target box frontmost Z by at least (0.7 * occ_w_depth + 25 mm)
    max_occ_z = max(120.0, min_target_z - 0.7 * occ_w_depth - 25.0)
    desired_gap = float(rng.uniform(130.0, 210.0))
    desired_frac = max(0.55, min(0.88, (anchor_dist - desired_gap) / max(1.0, anchor_dist)))
    p_ray = rig_mid + desired_frac * dir_vec
    if p_ray[2] > max_occ_z and p_ray[2] > 1.0:
        p_ray = rig_mid + (max_occ_z / p_ray[2]) * (p_ray - rig_mid)

    # Exact height of the line-of-sight point p_ray above the support plane
    h_ray = float(np.dot(n_true, p_ray) + h_true)
    p_floor = p_ray - h_ray * n_true
    # Make occluder tall enough that p_ray passes squarely through its upper body
    occ_h = max(0.65 * H, h_ray + 0.30 * H)
    occ_h = min(occ_h, max(60.0, 0.85 * h_true))
    occ_center = p_floor + 0.5 * occ_h * n_true

    occ_yaw = math.radians(float(rng.uniform(-16.0, 16.0)))
    occ_u = math.cos(occ_yaw) * e_x_w + math.sin(occ_yaw) * e_z_w
    occ_v = -math.sin(occ_yaw) * e_x_w + math.cos(occ_yaw) * e_z_w

    occ = build_cuboid_from_center(
        occ_center,
        (occ_l_width, occ_w_depth, occ_h),
        n_true,
        occ_u,
        occ_v,
        face_id_offset=10,
    )
    if float(occ.corners[:, 2].min()) < 40.0:
        shift_z = (45.0 - float(occ.corners[:, 2].min())) / max(0.2, float(e_z_w[2]))
        occ_center = occ_center + shift_z * e_z_w
        occ = build_cuboid_from_center(
            occ_center,
            (occ_l_width, occ_w_depth, occ_h),
            n_true,
            occ_u,
            occ_v,
            face_id_offset=10,
        )
    return occ


def face_visibility_summary(cuboid: CuboidModel, cam_true: dict[str, Any]) -> dict[str, Any]:
    """Compute analytical front-facing status of each box face for both eyes."""
    o_l = np.zeros(3, dtype=np.float64)
    o_r = np.array([float(cam_true["baseline_mm"]), 0.0, 0.0], dtype=np.float64)
    out: dict[str, Any] = {}
    for f in cuboid.faces:
        dot_l = float(np.dot(o_l - f.origin, f.normal))
        dot_r = float(np.dot(o_r - f.origin, f.normal))
        out[f.name] = {
            "face_id": f.face_id,
            "visible_left": bool(dot_l > 0.0),
            "visible_right": bool(dot_r > 0.0),
            "co_visible": bool(dot_l > 0.0 and dot_r > 0.0),
        }
    return out
