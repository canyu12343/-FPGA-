"""Pure-NumPy stereo projection, upright rotation, and binocular face support."""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np

from .contracts import BoxModel, CameraModel


FACE_NAMES = ("long_wall", "narrow_wall", "top_face")

# Canonical 8 corner local coordinates matching BoxModel.corners_3d() bit order
# (bit0=H in {0,1}, bit1=W in {-0.5,+0.5}, bit2=L in {-0.5,+0.5}).
CORNER_LOCAL_XI = np.array(
    [
        [-0.5, -0.5, 0.0],  # 0
        [-0.5, -0.5, 1.0],  # 1
        [-0.5, 0.5, 0.0],   # 2
        [-0.5, 0.5, 1.0],   # 3
        [0.5, -0.5, 0.0],   # 4
        [0.5, -0.5, 1.0],   # 5
        [0.5, 0.5, 0.0],    # 6
        [0.5, 0.5, 1.0],    # 7
    ],
    dtype=np.float64,
)

# Static corner index tuples (matching _face_quad_local order) for (axis_idx, sign>0)
_FACE_CORNER_IDS: dict[tuple[int, bool], tuple[int, int, int, int]] = {
    (1, True): (2, 6, 7, 3),   # long_wall, +e_W
    (1, False): (0, 4, 5, 1),  # long_wall, -e_W
    (0, True): (4, 6, 7, 5),   # narrow_wall, +e_L
    (0, False): (0, 2, 3, 1),  # narrow_wall, -e_L
    (2, True): (1, 5, 7, 3),   # top_face, +e_H
    (2, False): (1, 5, 7, 3),
}

# Fixed 12 cuboid edges (a < b) and per-(axis_idx, sign>0) 4 edge indices
CUBOID_EDGE_A = np.array([0, 2, 4, 6, 0, 1, 4, 5, 0, 1, 2, 3], dtype=np.intp)
CUBOID_EDGE_B = np.array([1, 3, 5, 7, 2, 3, 6, 7, 4, 5, 6, 7], dtype=np.intp)
_FACE_EDGE_IDS: dict[tuple[int, bool], tuple[int, int, int, int]] = {
    (1, True): (10, 3, 11, 1),
    (1, False): (8, 2, 9, 0),
    (0, True): (6, 3, 7, 2),
    (0, False): (4, 1, 5, 0),
    (2, True): (9, 7, 11, 5),
    (2, False): (9, 7, 11, 5),
}

_QUAD_NEXT = np.array([1, 2, 3, 0], dtype=np.intp)
_QUAD_PREV = np.array([3, 0, 1, 2], dtype=np.intp)


@dataclass(frozen=True)
class BatchedFaces:
    """Vectorized face visibility & binocular 13x11 support for M rotated poses x 3 faces.

    Face order along axis 1 is always (0=long_wall, 1=narrow_wall, 2=top_face).
    """

    visible: np.ndarray  # (M, 3) bool
    sign: np.ndarray  # (M, 3) float (+1 or -1)
    normal: np.ndarray  # (M, 3, 3)
    aperture_px: np.ndarray  # (M, 3)
    cos_incidence: np.ndarray  # (M, 3)
    valid_px: np.ndarray  # (M, 3) int64
    span_u: np.ndarray  # (M, 3)
    span_v: np.ndarray  # (M, 3)
    window_disp_spread_px: np.ndarray  # (M, 3)
    sample_local_coords: np.ndarray  # (M, 3, 9, 3)
    sample_counts: np.ndarray  # (M, 3) int64 (0..9)


@dataclass(frozen=True)
class FaceVisibility:
    """Geometric visibility and binocular matching-window support of one face."""

    name: str
    visible_binocular: bool
    normal: np.ndarray  # outward unit normal (3,)
    sign: float  # +1 or -1 along the face's normal axis
    axis_idx: int  # 0 (narrow_wall, normal +-e_L), 1 (long_wall, normal +-e_W), 2 (top_face, +e_H)
    aperture_px: float  # worst-case altitude of projected quad across both eyes
    cos_incidence: float  # min(left, right) cos(viewing incidence angle)
    valid_px: int  # integer left pixels where full binocular 13x11 window fits inside face
    span_u: float  # fractional coverage along face local axis 1 (0..1)
    span_v: float  # fractional coverage along face local axis 2 (0..1)
    window_disp_spread_px: float  # disparity spread across 13x11 matching window
    sample_local_coords: np.ndarray  # (M, 3) dimensionless (xi_L, xi_W, xi_H) interior samples
    quad_3d: np.ndarray  # (4, 3) face corners in CCW/ordered loop
    quad_left: np.ndarray  # (4, 2)
    quad_right: np.ndarray  # (4, 2)


@dataclass(frozen=True)
class PoseSafety:
    """Stereo bounds & reachability summary at one candidate pose."""

    safe: bool
    in_z_range: bool
    in_disp_range: bool
    in_left_frame: bool
    in_right_frame: bool
    min_z_mm: float
    min_disp_px: float
    max_disp_px: float
    left_margin_px: float
    right_margin_px: float
    top_margin_px: float
    bottom_margin_px: float


def rodrigues_rotate_batch(vectors: np.ndarray, axis: np.ndarray, angles_rad: np.ndarray) -> np.ndarray:
    """Rotate vectors (..., 3) around unit `axis` by each angle in `angles_rad` (A,).

    Returns array of shape (A, ..., 3).
    """
    u = axis / np.sqrt(float(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]))
    v = np.asarray(vectors, dtype=np.float64)
    a = np.asarray(angles_rad, dtype=np.float64)
    c = np.cos(a).reshape((-1,) + (1,) * v.ndim)
    s = np.sin(a).reshape((-1,) + (1,) * v.ndim)
    dot = np.tensordot(v, u, axes=([-1], [0]))[..., None] * u
    cross = np.cross(u, v)
    return dot[None, ...] + (v - dot)[None, ...] * c + cross[None, ...] * s


def rotate_box(box: BoxModel, delta_deg: float) -> BoxModel:
    """Rotate box around up_axis passing through bottom_center_mm by delta_deg."""
    rad = np.array([np.deg2rad(float(delta_deg))], dtype=np.float64)
    new_axes = rodrigues_rotate_batch(box.axes, box.up_axis, rad)[0]
    new_axes[2] = box.up_axis
    return BoxModel(
        bottom_center_mm=box.bottom_center_mm.copy(),
        dims_mm=box.dims_mm.copy(),
        axes=new_axes,
    )


def project_stereo(
    pts_3d: np.ndarray,
    cam: CameraModel,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Project (..., 3) 3D points in left-rectified mm to left_uv, right_uv, disp, z."""
    pts = np.asarray(pts_3d, dtype=np.float64)
    z = pts[..., 2]
    z_safe = np.where(z > 1e-3, z, 1e-3)
    inv_z = 1.0 / z_safe
    u_l = cam.fx * pts[..., 0] * inv_z + cam.cx
    v_l = cam.fy * pts[..., 1] * inv_z + cam.cy
    disp = cam.fx * cam.baseline_mm * inv_z + cam.d_cx
    u_r = u_l - disp
    left = np.empty(pts.shape[:-1] + (2,), dtype=np.float64)
    left[..., 0] = u_l
    left[..., 1] = v_l
    right = np.empty(pts.shape[:-1] + (2,), dtype=np.float64)
    right[..., 0] = u_r
    right[..., 1] = v_l
    return left, right, disp, z


def evaluate_pose_safety(corners_3d: np.ndarray, cam: CameraModel) -> PoseSafety:
    """Check all 8 corners against Z, disparity, and left/right image margins."""
    left, right, disp, z = project_stereo(corners_3d, cam)
    min_z = float(z.min())
    in_z = min_z > cam.z_min_mm
    min_d = float(disp.min())
    max_d = float(disp.max())
    in_disp = bool(in_z and (min_d > cam.disp_min) and (max_d < cam.disp_max))

    b = cam.border_px
    w_lim = float(cam.width) - b
    h_lim = float(cam.height) - b

    l_min_x = float(left[:, 0].min() - b)
    l_max_x = float(w_lim - left[:, 0].max())
    l_min_y = float(left[:, 1].min() - b)
    l_max_y = float(h_lim - left[:, 1].max())

    r_min_x = float(right[:, 0].min() - b)
    r_max_x = float(w_lim - right[:, 0].max())

    in_left = bool(in_z and min(l_min_x, l_max_x, l_min_y, l_max_y) >= 0.0)
    in_right = bool(in_z and min(r_min_x, r_max_x, l_min_y, l_max_y) >= 0.0)
    safe = bool(in_z and in_disp and in_left and in_right)

    return PoseSafety(
        safe=safe,
        in_z_range=in_z,
        in_disp_range=in_disp,
        in_left_frame=in_left,
        in_right_frame=in_right,
        min_z_mm=min_z,
        min_disp_px=min_d,
        max_disp_px=max_d,
        left_margin_px=min(l_min_x, r_min_x),
        right_margin_px=min(l_max_x, r_max_x),
        top_margin_px=l_min_y,
        bottom_margin_px=l_max_y,
    )


def project_rotated_corners_batch(
    box: BoxModel,
    cam: CameraModel,
    angles_deg: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Rotate box axes & 8 corners for a batch of angles and project in one vectorized pass.

    Returns (rot_axes (A,3,3), rot_corners (A,8,3), left (A,8,2), right (A,8,2), disp (A,8), z (A,8)).
    """
    angles_rad = np.deg2rad(angles_deg)
    rot_axes = rodrigues_rotate_batch(box.axes, box.up_axis, angles_rad)
    rot_axes[:, 2, :] = box.up_axis[None, :]
    # corners = bottom_center + (CORNER_LOCAL_XI * dims) @ rot_axes
    scaled_xi = CORNER_LOCAL_XI * box.dims_mm[None, :]  # (8, 3)
    rot_corners = box.bottom_center_mm[None, None, :] + np.einsum("ci,aij->acj", scaled_xi, rot_axes)
    left, right, disp, z = project_stereo(rot_corners, cam)
    return rot_axes, rot_corners, left, right, disp, z


def safety_flags_from_projections(
    left: np.ndarray,
    right: np.ndarray,
    disp: np.ndarray,
    z: np.ndarray,
    cam: CameraModel,
) -> np.ndarray:
    """Evaluate stereo safety flags from already-projected batch corners."""
    b = cam.border_px
    w_lim = float(cam.width) - b
    h_lim = float(cam.height) - b
    ok = np.all(z > cam.z_min_mm, axis=1)
    ok &= np.all((disp > cam.disp_min) & (disp < cam.disp_max), axis=1)
    ok &= np.all(
        (left[..., 0] >= b)
        & (left[..., 0] <= w_lim)
        & (left[..., 1] >= b)
        & (left[..., 1] <= h_lim),
        axis=1,
    )
    ok &= np.all((right[..., 0] >= b) & (right[..., 0] <= w_lim), axis=1)
    return ok


def sweep_safety_flags(box: BoxModel, cam: CameraModel, angles_deg: np.ndarray) -> np.ndarray:
    """Vectorized safety check across a 1D array of relative angles (deg)."""
    _, _, left, right, disp, z = project_rotated_corners_batch(box, cam, angles_deg)
    return safety_flags_from_projections(left, right, disp, z, cam)


def quad_aperture_px(quad: np.ndarray) -> float:
    """Smallest altitude to opposing edges of a 2D quadrilateral (4, 2)."""
    ab = quad[_QUAD_NEXT] - quad
    ac = quad[_QUAD_PREV] - quad
    area = np.abs(ab[:, 0] * ac[:, 1] - ab[:, 1] * ac[:, 0])
    len_ab = np.sqrt(ab[:, 0] * ab[:, 0] + ab[:, 1] * ab[:, 1])
    len_ac = np.sqrt(ac[:, 0] * ac[:, 0] + ac[:, 1] * ac[:, 1])
    denom = np.maximum(1e-8, np.maximum(len_ab, len_ac))
    return float((area / denom).min())


def _inset_halfplanes(quad: np.ndarray, pad_x: float, pad_y: float) -> np.ndarray | None:
    """Build inward-pointing half-planes a*u + b*v + c > 0 inset by (pad_x, pad_y)."""
    edges = quad[_QUAD_NEXT] - quad
    nx = -edges[:, 1]
    ny = edges[:, 0]
    lengths = np.sqrt(nx * nx + ny * ny)
    if float(lengths.min()) <= 1e-5:
        return None
    inv_len = 1.0 / lengths
    nx = nx * inv_len
    ny = ny * inv_len
    cx = 0.25 * (quad[0, 0] + quad[1, 0] + quad[2, 0] + quad[3, 0])
    cy = 0.25 * (quad[0, 1] + quad[1, 1] + quad[2, 1] + quad[3, 1])
    dots = (cx - quad[:, 0]) * nx + (cy - quad[:, 1]) * ny
    signs = np.sign(dots)
    if abs(float(signs[0] + signs[1] + signs[2] + signs[3])) < 3.5:
        return None
    nx = nx * signs
    ny = ny * signs
    offset = -(quad[:, 0] * nx + quad[:, 1] * ny) - (np.abs(nx) * pad_x + np.abs(ny) * pad_y)
    out = np.empty((4, 3), dtype=np.float64)
    out[:, 0] = nx
    out[:, 1] = ny
    out[:, 2] = offset
    return out


def _face_quad_local(axis_idx: int, sign: float) -> np.ndarray:
    """Return 4 face corners in dimensionless box local coords (xi_L, xi_W, xi_H)."""
    return CORNER_LOCAL_XI[list(_FACE_CORNER_IDS[(axis_idx, sign >= 0.0)])]


def local_to_world(box: BoxModel, local_xi: np.ndarray) -> np.ndarray:
    """Convert dimensionless (..., 3) local coords (xi_L, xi_W, xi_H) to 3D camera mm."""
    scaled = local_xi * box.dims_mm
    return box.bottom_center_mm + scaled @ box.axes


def _select_face_orientation(
    axes: np.ndarray,
    center: np.ndarray,
    dims: np.ndarray,
    mid_x: float,
    axis_idx: int,
) -> tuple[float, np.ndarray, float]:
    """Select the camera-facing side (+1 or -1) for wall axes (0 or 1), or +1 for top (2)."""
    if axis_idx == 2:
        n = axes[2]
        p = float(n[0] * center[0] + n[1] * center[1] + n[2] * center[2] + 0.5 * dims[2])
        return 1.0, n, p

    n0 = axes[axis_idx]
    dot_mid = n0[0] * (mid_x - center[0]) - n0[1] * center[1] - n0[2] * center[2]
    sign = 1.0 if dot_mid >= 0.0 else -1.0
    n = n0 if sign > 0.0 else -n0
    p = float(n[0] * center[0] + n[1] * center[1] + n[2] * center[2] + 0.5 * dims[axis_idx])
    return sign, n, p


def inspect_face_from_corners(
    box: BoxModel,
    cam: CameraModel,
    name: str,
    corners_3d: np.ndarray,
    corners_left: np.ndarray,
    corners_right: np.ndarray,
    corners_z: np.ndarray,
    *,
    center_mm: np.ndarray | None = None,
) -> FaceVisibility:
    """Fast face visibility & binocular 13x11 support using already-projected 8 box corners."""
    if name == "long_wall":
        axis_idx = 1
        span_a0, span_a1 = 0, 2
    elif name == "narrow_wall":
        axis_idx = 0
        span_a0, span_a1 = 1, 2
    elif name == "top_face":
        axis_idx = 2
        span_a0, span_a1 = 0, 1
    else:
        raise ValueError(f"Unknown face name: {name}")

    center = box.center_mm if center_mm is None else center_mm
    sign, normal, plane_p = _select_face_orientation(
        box.axes, center, box.dims_mm, 0.5 * cam.baseline_mm, axis_idx
    )
    cids = _FACE_CORNER_IDS[(axis_idx, sign >= 0.0)]
    cids_list = list(cids)
    quad_3d = corners_3d[cids_list]
    quad_left = corners_left[cids_list]
    quad_right = corners_right[cids_list]
    quad_z = corners_z[cids_list]

    empty = FaceVisibility(
        name=name,
        visible_binocular=False,
        normal=normal,
        sign=sign,
        axis_idx=axis_idx,
        aperture_px=0.0,
        cos_incidence=0.0,
        valid_px=0,
        span_u=0.0,
        span_v=0.0,
        window_disp_spread_px=0.0,
        sample_local_coords=np.zeros((0, 3), dtype=np.float64),
        quad_3d=quad_3d,
        quad_left=quad_left,
        quad_right=quad_right,
    )

    if float(quad_z.min()) <= cam.z_min_mm:
        return empty
    if plane_p >= -1e-2 or plane_p >= cam.baseline_mm * float(normal[0]) - 1e-2:
        return empty

    fc_x = 0.25 * float(quad_3d[0, 0] + quad_3d[1, 0] + quad_3d[2, 0] + quad_3d[3, 0])
    fc_y = 0.25 * float(quad_3d[0, 1] + quad_3d[1, 1] + quad_3d[2, 1] + quad_3d[3, 1])
    fc_z = 0.25 * float(quad_3d[0, 2] + quad_3d[1, 2] + quad_3d[2, 2] + quad_3d[3, 2])
    n0, n1, n2 = float(normal[0]), float(normal[1]), float(normal[2])

    vl_norm = max(1e-9, float(np.sqrt(fc_x * fc_x + fc_y * fc_y + fc_z * fc_z)))
    cos_l = -(n0 * fc_x + n1 * fc_y + n2 * fc_z) / vl_norm
    rx = cam.baseline_mm - fc_x
    vr_norm = max(1e-9, float(np.sqrt(rx * rx + fc_y * fc_y + fc_z * fc_z)))
    cos_r = (n0 * rx - n1 * fc_y - n2 * fc_z) / vr_norm
    cos_inc = cos_l if cos_l < cos_r else cos_r
    if cos_inc <= 1e-4:
        return empty

    ap_l = quad_aperture_px(quad_left)
    ap_r = quad_aperture_px(quad_right)
    aperture = ap_l if ap_l < ap_r else ap_r

    # Exact affine disparity plane: d(u, v) = d_u * u + d_v * v + d_0
    scale = cam.fx * cam.baseline_mm / plane_p
    d_u = scale * (n0 / cam.fx)
    d_v = scale * (n1 / cam.fy)
    d_0 = scale * (n2 - n0 * cam.cx / cam.fx - n1 * cam.cy / cam.fy) + cam.d_cx
    win_disp_spread = float(abs(d_u) * cam.win_half_x + abs(d_v) * cam.win_half_y)

    hp_l = _inset_halfplanes(quad_left, cam.win_half_x, cam.win_half_y)
    hp_r = _inset_halfplanes(quad_right, cam.win_half_x + cam.right_x_pad, cam.win_half_y)
    if hp_l is None or hp_r is None:
        return FaceVisibility(
            name=name,
            visible_binocular=True,
            normal=normal,
            sign=sign,
            axis_idx=axis_idx,
            aperture_px=aperture,
            cos_incidence=cos_inc,
            valid_px=0,
            span_u=0.0,
            span_v=0.0,
            window_disp_spread_px=win_disp_spread,
            sample_local_coords=np.zeros((0, 3), dtype=np.float64),
            quad_3d=quad_3d,
            quad_left=quad_left,
            quad_right=quad_right,
        )

    b = cam.border_px
    low = max(int(np.ceil(b)), int(np.ceil(float(quad_left[:, 1].min()))))
    high = min(int(np.floor(cam.height - 1 - b)), int(np.floor(float(quad_left[:, 1].max()))))
    if high < low:
        return FaceVisibility(
            name=name,
            visible_binocular=True,
            normal=normal,
            sign=sign,
            axis_idx=axis_idx,
            aperture_px=aperture,
            cos_incidence=cos_inc,
            valid_px=0,
            span_u=0.0,
            span_v=0.0,
            window_disp_spread_px=win_disp_spread,
            sample_local_coords=np.zeros((0, 3), dtype=np.float64),
            quad_3d=quad_3d,
            quad_left=quad_left,
            quad_right=quad_right,
        )

    # Assemble all 12 half-plane constraints in left (u, v) coordinates directly
    constraints = np.empty((12, 3), dtype=np.float64)
    constraints[0:4] = hp_l
    # hp_r pulled back to left coords: u_R = u_L - (d_u * u_L + d_v * v + d_0)
    hp_r_a = hp_r[:, 0]
    constraints[4:8, 0] = hp_r_a * (1.0 - d_u)
    constraints[4:8, 1] = hp_r[:, 1] - hp_r_a * d_v
    constraints[4:8, 2] = hp_r[:, 2] - hp_r_a * d_0
    # Right border & disparity bounds
    xt_a = 1.0 - d_u
    xt_b = -d_v
    xt_c = -d_0
    constraints[8, 0] = xt_a
    constraints[8, 1] = xt_b
    constraints[8, 2] = xt_c - (b + cam.right_x_pad)
    constraints[9, 0] = -xt_a
    constraints[9, 1] = -xt_b
    constraints[9, 2] = -xt_c + (float(cam.width) - b - cam.right_x_pad)
    constraints[10, 0] = d_u
    constraints[10, 1] = d_v
    constraints[10, 2] = d_0 - cam.disp_min
    constraints[11, 0] = -d_u
    constraints[11, 1] = -d_v
    constraints[11, 2] = -d_0 + cam.disp_max
    constraints[:, 2] -= 1e-9

    a_c = constraints[:, 0]
    b_c = constraints[:, 1]
    c_c = constraints[:, 2]

    y_rows = np.arange(low, high + 1, dtype=np.float64)
    rest = y_rows[:, None] * b_c[None, :] + c_c[None, :]

    pos_mask = a_c > 1e-14
    neg_mask = a_c < -1e-14
    zero_mask = ~(pos_mask | neg_mask)

    lo_init = float(np.ceil(b))
    hi_init = float(np.floor(cam.width - 1 - b))

    if np.any(pos_mask):
        lo_bounds = np.floor(-rest[:, pos_mask] / a_c[pos_mask][None, :]) + 1.0
        lo = np.maximum(lo_init, lo_bounds.max(axis=1))
    else:
        lo = np.full(y_rows.size, lo_init, dtype=np.float64)

    if np.any(neg_mask):
        hi_bounds = np.ceil(-rest[:, neg_mask] / a_c[neg_mask][None, :]) - 1.0
        hi = np.minimum(hi_init, hi_bounds.min(axis=1))
    else:
        hi = np.full(y_rows.size, hi_init, dtype=np.float64)

    valid = lo <= hi
    if np.any(zero_mask):
        valid &= np.all(rest[:, zero_mask] > 0.0, axis=1)

    if not np.any(valid):
        return FaceVisibility(
            name=name,
            visible_binocular=True,
            normal=normal,
            sign=sign,
            axis_idx=axis_idx,
            aperture_px=aperture,
            cos_incidence=cos_inc,
            valid_px=0,
            span_u=0.0,
            span_v=0.0,
            window_disp_spread_px=win_disp_spread,
            sample_local_coords=np.zeros((0, 3), dtype=np.float64),
            quad_3d=quad_3d,
            quad_left=quad_left,
            quad_right=quad_right,
        )

    yv = y_rows[valid]
    lov = lo[valid]
    hiv = hi[valid]
    valid_px = int((hiv - lov + 1.0).sum())

    # Back-project interval endpoints to compute exact face-coordinate spans
    n_v = yv.size
    u_end = np.empty(2 * n_v, dtype=np.float64)
    u_end[:n_v] = lov
    u_end[n_v:] = hiv
    v_end = np.empty(2 * n_v, dtype=np.float64)
    v_end[:n_v] = yv
    v_end[n_v:] = yv

    inv_fx = 1.0 / cam.fx
    inv_fy = 1.0 / cam.fy
    rx_e = (u_end - cam.cx) * inv_fx
    ry_e = (v_end - cam.cy) * inv_fy
    denom = rx_e * n0 + ry_e * n1 + n2
    good_ray = denom < -1e-6
    if not np.any(good_ray):
        return empty
    t_e = plane_p / denom[good_ray]
    dx_e = rx_e[good_ray] * t_e - float(box.bottom_center_mm[0])
    dy_e = ry_e[good_ray] * t_e - float(box.bottom_center_mm[1])
    dz_e = t_e - float(box.bottom_center_mm[2])
    ax0 = box.axes[span_a0]
    ax1 = box.axes[span_a1]
    proj0 = (dx_e * ax0[0] + dy_e * ax0[1] + dz_e * ax0[2]) / float(box.dims_mm[span_a0])
    proj1 = (dx_e * ax1[0] + dy_e * ax1[1] + dz_e * ax1[2]) / float(box.dims_mm[span_a1])
    span_u = float(proj0.max() - proj0.min())
    span_v = float(proj1.max() - proj1.min())

    # Deterministically pick up to 3x3=9 well-spaced interior sample points on valid scanlines
    if n_v == 1:
        row_idxs = (0,)
    elif n_v == 2:
        row_idxs = (0, 1)
    else:
        row_idxs = (0, int(round(0.5 * (n_v - 1))), n_v - 1)

    su = np.empty(9, dtype=np.float64)
    sv = np.empty(9, dtype=np.float64)
    cnt = 0
    for r_idx in row_idxs:
        x0 = float(lov[r_idx])
        x1 = float(hiv[r_idx])
        yy = float(yv[r_idx])
        if x1 - x0 < 1.5:
            su[cnt] = 0.5 * (x0 + x1)
            sv[cnt] = yy
            cnt += 1
        else:
            su[cnt] = x0
            sv[cnt] = yy
            su[cnt + 1] = 0.5 * (x0 + x1)
            sv[cnt + 1] = yy
            su[cnt + 2] = x1
            sv[cnt + 2] = yy
            cnt += 3

    su = su[:cnt]
    sv = sv[:cnt]
    srx = (su - cam.cx) * inv_fx
    sry = (sv - cam.cy) * inv_fy
    st = plane_p / (srx * n0 + sry * n1 + n2)
    spts = np.empty((cnt, 3), dtype=np.float64)
    spts[:, 0] = srx * st - box.bottom_center_mm[0]
    spts[:, 1] = sry * st - box.bottom_center_mm[1]
    spts[:, 2] = st - box.bottom_center_mm[2]
    slocal = (spts @ box.axes.T) / box.dims_mm[None, :]
    if axis_idx == 2:
        slocal[:, 2] = 1.0
    else:
        slocal[:, axis_idx] = 0.5 * sign
    np.clip(slocal[:, 0], -0.5, 0.5, out=slocal[:, 0])
    np.clip(slocal[:, 1], -0.5, 0.5, out=slocal[:, 1])
    np.clip(slocal[:, 2], 0.0, 1.0, out=slocal[:, 2])

    return FaceVisibility(
        name=name,
        visible_binocular=True,
        normal=normal,
        sign=sign,
        axis_idx=axis_idx,
        aperture_px=aperture,
        cos_incidence=cos_inc,
        valid_px=valid_px,
        span_u=1.0 if span_u > 1.0 else (0.0 if span_u < 0.0 else span_u),
        span_v=1.0 if span_v > 1.0 else (0.0 if span_v < 0.0 else span_v),
        window_disp_spread_px=win_disp_spread,
        sample_local_coords=slocal,
        quad_3d=quad_3d,
        quad_left=quad_left,
        quad_right=quad_right,
    )


def inspect_face(box: BoxModel, cam: CameraModel, name: str) -> FaceVisibility:
    """Compute exact binocular visibility, 13x11 interior support, and sample points for a face."""
    corners_3d = box.corners_3d()
    corners_left, corners_right, _, corners_z = project_stereo(corners_3d, cam)
    return inspect_face_from_corners(
        box, cam, name, corners_3d, corners_left, corners_right, corners_z
    )


def inspect_all_faces(box: BoxModel, cam: CameraModel) -> dict[str, FaceVisibility]:
    corners_3d = box.corners_3d()
    corners_left, corners_right, _, corners_z = project_stereo(corners_3d, cam)
    center = box.center_mm
    return {
        name: inspect_face_from_corners(
            box, cam, name, corners_3d, corners_left, corners_right, corners_z, center_mm=center
        )
        for name in FACE_NAMES
    }


def inspect_all_faces_from_corners(
    box: BoxModel,
    cam: CameraModel,
    corners_3d: np.ndarray,
    corners_left: np.ndarray,
    corners_right: np.ndarray,
    corners_z: np.ndarray,
    *,
    center_mm: np.ndarray | None = None,
) -> dict[str, FaceVisibility]:
    center = box.center_mm if center_mm is None else center_mm
    return {
        name: inspect_face_from_corners(
            box, cam, name, corners_3d, corners_left, corners_right, corners_z, center_mm=center
        )
        for name in FACE_NAMES
    }


def _quad_aperture_batch(quads: np.ndarray) -> np.ndarray:
    """Smallest altitude for (..., 4, 2) quadrilaterals."""
    ab = quads[..., _QUAD_NEXT, :] - quads
    ac = quads[..., _QUAD_PREV, :] - quads
    area = np.abs(ab[..., 0] * ac[..., 1] - ab[..., 1] * ac[..., 0])
    len_ab = np.sqrt(ab[..., 0] * ab[..., 0] + ab[..., 1] * ab[..., 1])
    len_ac = np.sqrt(ac[..., 0] * ac[..., 0] + ac[..., 1] * ac[..., 1])
    denom = np.maximum(1e-8, np.maximum(len_ab, len_ac))
    return (area / denom).min(axis=-1)


def _inset_halfplanes_batch(
    quads: np.ndarray,
    pad_x: float,
    pad_y: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Vectorized inward half-planes (N, 4, 3) and validity mask (N,) for (N, 4, 2) quads."""
    edges = quads[:, _QUAD_NEXT, :] - quads
    nx = -edges[:, :, 1]
    ny = edges[:, :, 0]
    lengths = np.sqrt(nx * nx + ny * ny)
    ok = lengths.min(axis=1) > 1e-5
    inv_len = np.where(lengths > 1e-12, 1.0 / np.where(lengths > 1e-12, lengths, 1.0), 0.0)
    nx = nx * inv_len
    ny = ny * inv_len
    cent = quads.mean(axis=1, keepdims=True)
    signs = np.sign((cent[:, :, 0] - quads[:, :, 0]) * nx + (cent[:, :, 1] - quads[:, :, 1]) * ny)
    ok &= np.abs(signs.sum(axis=1)) >= 3.5
    nx = nx * signs
    ny = ny * signs
    offset = -(quads[:, :, 0] * nx + quads[:, :, 1] * ny) - (np.abs(nx) * pad_x + np.abs(ny) * pad_y)
    hp = np.empty((quads.shape[0], 4, 3), dtype=np.float64)
    hp[:, :, 0] = nx
    hp[:, :, 1] = ny
    hp[:, :, 2] = offset
    return hp, ok


def inspect_faces_batch(
    box: BoxModel,
    cam: CameraModel,
    rot_axes: np.ndarray,
    rot_c3: np.ndarray,
    rot_l: np.ndarray,
    rot_r: np.ndarray,
    rot_z: np.ndarray,
    *,
    center_mm: np.ndarray | None = None,
) -> BatchedFaces:
    """Vectorized binocular visibility & 13x11 scanline support for M angles x 3 faces.

    Mathematically identical to calling inspect_face_from_corners for each angle and face.
    """
    M = rot_axes.shape[0]
    center = box.center_mm if center_mm is None else center_mm
    dims = box.dims_mm
    mid = np.array([0.5 * cam.baseline_mm, 0.0, 0.0], dtype=np.float64)
    delta_mid = mid - center  # (3,)

    # Face order: 0=long_wall (axis 1), 1=narrow_wall (axis 0), 2=top_face (axis 2)
    face_axes_idx = (1, 0, 2)
    span_a0_arr = np.array([0, 1, 0], dtype=np.intp)
    span_a1_arr = np.array([2, 2, 1], dtype=np.intp)

    signs = np.ones((M, 3), dtype=np.float64)
    normals = np.empty((M, 3, 3), dtype=np.float64)
    plane_p = np.empty((M, 3), dtype=np.float64)
    cids = np.empty((M, 3, 4), dtype=np.intp)

    # Precomputed corner-id pairs [neg_tuple, pos_tuple]
    cid_pos_1 = np.array(_FACE_CORNER_IDS[(1, True)], dtype=np.intp)
    cid_neg_1 = np.array(_FACE_CORNER_IDS[(1, False)], dtype=np.intp)
    cid_pos_0 = np.array(_FACE_CORNER_IDS[(0, True)], dtype=np.intp)
    cid_neg_0 = np.array(_FACE_CORNER_IDS[(0, False)], dtype=np.intp)
    cid_top = np.array(_FACE_CORNER_IDS[(2, True)], dtype=np.intp)

    # Face 0: long_wall (axis 1)
    n0_1 = rot_axes[:, 1, :]  # (M, 3)
    pos_1 = (n0_1 @ delta_mid) >= 0.0
    signs[:, 0] = np.where(pos_1, 1.0, -1.0)
    normals[:, 0, :] = n0_1 * signs[:, 0:1]
    plane_p[:, 0] = normals[:, 0, :] @ center + 0.5 * dims[1]
    cids[:, 0, :] = np.where(pos_1[:, None], cid_pos_1[None, :], cid_neg_1[None, :])

    # Face 1: narrow_wall (axis 0)
    n0_0 = rot_axes[:, 0, :]
    pos_0 = (n0_0 @ delta_mid) >= 0.0
    signs[:, 1] = np.where(pos_0, 1.0, -1.0)
    normals[:, 1, :] = n0_0 * signs[:, 1:2]
    plane_p[:, 1] = normals[:, 1, :] @ center + 0.5 * dims[0]
    cids[:, 1, :] = np.where(pos_0[:, None], cid_pos_0[None, :], cid_neg_0[None, :])

    # Face 2: top_face (axis 2)
    normals[:, 2, :] = rot_axes[:, 2, :]
    plane_p[:, 2] = normals[:, 2, :] @ center + 0.5 * dims[2]
    cids[:, 2, :] = cid_top[None, :]

    # Gather quads: (M, 3, 4, ...)
    m_idx = np.arange(M, dtype=np.intp)[:, None, None]
    quad_3d = rot_c3[m_idx, cids]  # (M, 3, 4, 3)
    quad_l = rot_l[m_idx, cids]    # (M, 3, 4, 2)
    quad_r = rot_r[m_idx, cids]    # (M, 3, 4, 2)
    quad_z = rot_z[m_idx, cids]    # (M, 3, 4)

    # Binocular visibility & incidence
    fc = quad_3d.mean(axis=2)  # (M, 3, 3)
    vl = -fc
    vr = np.empty_like(fc)
    vr[:, :, 0] = cam.baseline_mm - fc[:, :, 0]
    vr[:, :, 1] = -fc[:, :, 1]
    vr[:, :, 2] = -fc[:, :, 2]
    vl_n = np.maximum(1e-9, np.sqrt(np.sum(vl * vl, axis=-1)))
    vr_n = np.maximum(1e-9, np.sqrt(np.sum(vr * vr, axis=-1)))
    cos_l = np.sum(normals * vl, axis=-1) / vl_n
    cos_r = np.sum(normals * vr, axis=-1) / vr_n
    cos_inc = np.minimum(cos_l, cos_r)

    vis = (
        (quad_z.min(axis=-1) > cam.z_min_mm)
        & (plane_p < -1e-2)
        & (plane_p < cam.baseline_mm * normals[:, :, 0] - 1e-2)
        & (cos_inc > 1e-4)
    )

    aperture = np.zeros((M, 3), dtype=np.float64)
    win_spread = np.zeros((M, 3), dtype=np.float64)
    valid_px = np.zeros((M, 3), dtype=np.int64)
    span_u = np.zeros((M, 3), dtype=np.float64)
    span_v = np.zeros((M, 3), dtype=np.float64)
    sample_local = np.zeros((M, 3, 9, 3), dtype=np.float64)
    sample_counts = np.zeros((M, 3), dtype=np.int64)

    vis_m, vis_f = np.nonzero(vis)
    K = vis_m.size
    if K == 0:
        return BatchedFaces(
            visible=vis,
            sign=signs,
            normal=normals,
            aperture_px=aperture,
            cos_incidence=np.where(vis, cos_inc, 0.0),
            valid_px=valid_px,
            span_u=span_u,
            span_v=span_v,
            window_disp_spread_px=win_spread,
            sample_local_coords=sample_local,
            sample_counts=sample_counts,
        )

    ql_v = quad_l[vis_m, vis_f]  # (K, 4, 2)
    qr_v = quad_r[vis_m, vis_f]  # (K, 4, 2)
    n_v = normals[vis_m, vis_f]  # (K, 3)
    p_v = plane_p[vis_m, vis_f]  # (K,)

    ap_v = np.minimum(_quad_aperture_batch(ql_v), _quad_aperture_batch(qr_v))
    aperture[vis_m, vis_f] = ap_v

    scale_v = (cam.fx * cam.baseline_mm) / p_v
    d_u = scale_v * (n_v[:, 0] / cam.fx)
    d_v = scale_v * (n_v[:, 1] / cam.fy)
    d_0 = scale_v * (n_v[:, 2] - n_v[:, 0] * (cam.cx / cam.fx) - n_v[:, 1] * (cam.cy / cam.fy)) + cam.d_cx
    ws_v = np.abs(d_u) * cam.win_half_x + np.abs(d_v) * cam.win_half_y
    win_spread[vis_m, vis_f] = ws_v

    hp_l, ok_l = _inset_halfplanes_batch(ql_v, cam.win_half_x, cam.win_half_y)
    hp_r, ok_r = _inset_halfplanes_batch(qr_v, cam.win_half_x + cam.right_x_pad, cam.win_half_y)

    b = cam.border_px
    low_arr = np.maximum(int(np.ceil(b)), np.ceil(ql_v[:, :, 1].min(axis=1)).astype(np.int64))
    high_arr = np.minimum(int(np.floor(cam.height - 1 - b)), np.floor(ql_v[:, :, 1].max(axis=1)).astype(np.int64))
    scan_ok = ok_l & ok_r & (high_arr >= low_arr)

    s_idx = np.flatnonzero(scan_ok)
    if s_idx.size > 0:
        Ks = s_idx.size
        hp_ls = hp_l[s_idx]
        hp_rs = hp_r[s_idx]
        du_s = d_u[s_idx]
        dv_s = d_v[s_idx]
        d0_s = d_0[s_idx]
        low_s = low_arr[s_idx]
        high_s = high_arr[s_idx]

        # Build (Ks, 12, 3) constraint tensor
        C = np.empty((Ks, 12, 3), dtype=np.float64)
        C[:, 0:4, :] = hp_ls
        hpr_a = hp_rs[:, :, 0]
        C[:, 4:8, 0] = hpr_a * (1.0 - du_s[:, None])
        C[:, 4:8, 1] = hp_rs[:, :, 1] - hpr_a * dv_s[:, None]
        C[:, 4:8, 2] = hp_rs[:, :, 2] - hpr_a * d0_s[:, None]
        C[:, 8, 0] = 1.0 - du_s
        C[:, 8, 1] = -dv_s
        C[:, 8, 2] = -d0_s - (b + cam.right_x_pad)
        C[:, 9, 0] = du_s - 1.0
        C[:, 9, 1] = dv_s
        C[:, 9, 2] = d0_s + (float(cam.width) - b - cam.right_x_pad)
        C[:, 10, 0] = du_s
        C[:, 10, 1] = dv_s
        C[:, 10, 2] = d0_s - cam.disp_min
        C[:, 11, 0] = -du_s
        C[:, 11, 1] = -dv_s
        C[:, 11, 2] = -d0_s + cam.disp_max
        C[:, :, 2] -= 1e-9

        a_c = C[:, :, 0]  # (Ks, 12)
        b_c = C[:, :, 1]  # (Ks, 12)
        c_c = C[:, :, 2]  # (Ks, 12)

        pos_m = a_c > 1e-14
        neg_m = a_c < -1e-14
        zero_m = ~(pos_m | neg_m)

        # Tighten [low_s, high_s] analytically using any horizontal (|a| <= 1e-14) constraints
        if np.any(zero_m):
            z_b = b_c
            z_c = c_c
            # If b > 0: y > -c/b -> y >= floor(-c/b) + 1
            zb_pos = zero_m & (z_b > 1e-14)
            if np.any(zb_pos):
                safe_zb = np.where(zb_pos, z_b, 1.0)
                y_lo_z = np.where(zb_pos, np.floor(-z_c / safe_zb) + 1.0, -np.inf).max(axis=1)
                low_s = np.maximum(low_s, np.where(np.isfinite(y_lo_z), y_lo_z, low_s).astype(np.int64))
            zb_neg = zero_m & (z_b < -1e-14)
            if np.any(zb_neg):
                safe_zb = np.where(zb_neg, z_b, -1.0)
                y_hi_z = np.where(zb_neg, np.ceil(-z_c / safe_zb) - 1.0, np.inf).min(axis=1)
                high_s = np.minimum(high_s, np.where(np.isfinite(y_hi_z), y_hi_z, high_s).astype(np.int64))
            zb_zero = zero_m & (np.abs(z_b) <= 1e-14)
            if np.any(zb_zero):
                bad_face = np.any(zb_zero & (z_c <= 0.0), axis=1)
                high_s = np.where(bad_face, low_s - 1, high_s)

        n_rows_s = np.maximum(0, high_s - low_s + 1)
        tot_rows = int(n_rows_s.sum())
        if tot_rows > 0:
            # Build flat 1D active rows (no padding across faces!)
            face_id = np.repeat(np.arange(Ks, dtype=np.intp), n_rows_s)
            starts = np.empty(Ks, dtype=np.int64)
            starts[0] = 0
            if Ks > 1:
                np.cumsum(n_rows_s[:-1], out=starts[1:])
            y_flat = (low_s[face_id] + (np.arange(tot_rows, dtype=np.int64) - starts[face_id])).astype(np.float64)

            # Pack active positive (lo) and negative (hi) half-planes compactly:
            # at most P_max <= 7 and N_max <= 7 instead of all 12 columns, with pre-divided -1/a!
            p_counts = pos_m.sum(axis=1)
            n_counts = neg_m.sum(axis=1)
            p_max = int(p_counts.max())
            n_max = int(n_counts.max())
            lo_init = float(np.ceil(b))
            hi_init = float(np.floor(cam.width - 1 - b))

            if p_max > 0:
                # Compact slope/intercept arrays of shape (Ks, p_max)
                m_pos = np.zeros((Ks, p_max), dtype=np.float64)
                q_pos = np.full((Ks, p_max), -1e18, dtype=np.float64)
                inv_a_p = np.where(pos_m, -1.0 / np.where(pos_m, a_c, 1.0), 0.0)
                pm_all = b_c * inv_a_p
                pq_all = c_c * inv_a_p
                # Sort pos_m True entries to the front columns (0..p_max-1)
                p_order = np.argsort(~pos_m, axis=1)[:, :p_max]
                ks_idx = np.arange(Ks, dtype=np.intp)[:, None]
                p_valid_col = pos_m[ks_idx, p_order]
                m_pos = np.where(p_valid_col, pm_all[ks_idx, p_order], 0.0)
                q_pos = np.where(p_valid_col, pq_all[ks_idx, p_order], -1e18)
                lo_vals = y_flat[:, None] * m_pos[face_id] + q_pos[face_id]
                lo_flat = np.maximum(lo_init, np.floor(lo_vals.max(axis=1)) + 1.0)
            else:
                lo_flat = np.full(tot_rows, lo_init, dtype=np.float64)

            if n_max > 0:
                inv_a_n = np.where(neg_m, -1.0 / np.where(neg_m, a_c, -1.0), 0.0)
                nm_all = b_c * inv_a_n
                nq_all = c_c * inv_a_n
                n_order = np.argsort(~neg_m, axis=1)[:, :n_max]
                ks_idx = np.arange(Ks, dtype=np.intp)[:, None]
                n_valid_col = neg_m[ks_idx, n_order]
                m_neg = np.where(n_valid_col, nm_all[ks_idx, n_order], 0.0)
                q_neg = np.where(n_valid_col, nq_all[ks_idx, n_order], 1e18)
                hi_vals = y_flat[:, None] * m_neg[face_id] + q_neg[face_id]
                hi_flat = np.minimum(hi_init, np.ceil(hi_vals.min(axis=1)) - 1.0)
            else:
                hi_flat = np.full(tot_rows, hi_init, dtype=np.float64)

            val_mask = lo_flat <= hi_flat
            if np.any(val_mask):
                vfid = face_id[val_mask]
                vy = y_flat[val_mask]
                vlo = lo_flat[val_mask]
                vhi = hi_flat[val_mask]

                # Group boundaries per unique active face in vfid (vfid is sorted!)
                uniq_f, first_pos, row_cnts = np.unique(vfid, return_index=True, return_counts=True)
                px_per_f = np.add.reduceat(vhi - vlo + 1.0, first_pos).astype(np.int64)

                # Vectorized endpoint back-projection for ALL valid rows across ALL faces at once!
                k_orig_all = s_idx[vfid]
                m_all = vis_m[k_orig_all]
                f_all = vis_f[k_orig_all]
                nf_all = normals[m_all, f_all]  # (Nv, 3)
                pf_all = plane_p[m_all, f_all]  # (Nv,)

                inv_fx = 1.0 / cam.fx
                inv_fy = 1.0 / cam.fy
                bc = box.bottom_center_mm
                ry_v = (vy - cam.cy) * inv_fy
                rx_lo = (vlo - cam.cx) * inv_fx
                rx_hi = (vhi - cam.cx) * inv_fx

                n0_v = nf_all[:, 0]
                n1_v = nf_all[:, 1]
                n2_v = nf_all[:, 2]
                ry_n1_n2 = ry_v * n1_v + n2_v
                den_lo = rx_lo * n0_v + ry_n1_n2
                den_hi = rx_hi * n0_v + ry_n1_n2
                ok_lo = den_lo < -1e-6
                ok_hi = den_hi < -1e-6

                t_lo = pf_all / np.where(ok_lo, den_lo, -1.0)
                t_hi = pf_all / np.where(ok_hi, den_hi, -1.0)

                sa0_v = span_a0_arr[f_all]
                sa1_v = span_a1_arr[f_all]
                ax0_v = rot_axes[m_all, sa0_v]  # (Nv, 3)
                ax1_v = rot_axes[m_all, sa1_v]  # (Nv, 3)
                inv_d0 = 1.0 / dims[sa0_v]
                inv_d1 = 1.0 / dims[sa1_v]

                p0_lo = ((rx_lo * t_lo - bc[0]) * ax0_v[:, 0] + (ry_v * t_lo - bc[1]) * ax0_v[:, 1] + (t_lo - bc[2]) * ax0_v[:, 2]) * inv_d0
                p0_hi = ((rx_hi * t_hi - bc[0]) * ax0_v[:, 0] + (ry_v * t_hi - bc[1]) * ax0_v[:, 1] + (t_hi - bc[2]) * ax0_v[:, 2]) * inv_d0
                p1_lo = ((rx_lo * t_lo - bc[0]) * ax1_v[:, 0] + (ry_v * t_lo - bc[1]) * ax1_v[:, 1] + (t_lo - bc[2]) * ax1_v[:, 2]) * inv_d1
                p1_hi = ((rx_hi * t_hi - bc[0]) * ax1_v[:, 0] + (ry_v * t_hi - bc[1]) * ax1_v[:, 1] + (t_hi - bc[2]) * ax1_v[:, 2]) * inv_d1

                # Per-row min/max over (lo, hi) endpoints, then reduceat per face
                row_p0_min = np.minimum(np.where(ok_lo, p0_lo, np.inf), np.where(ok_hi, p0_hi, np.inf))
                row_p0_max = np.maximum(np.where(ok_lo, p0_lo, -np.inf), np.where(ok_hi, p0_hi, -np.inf))
                row_p1_min = np.minimum(np.where(ok_lo, p1_lo, np.inf), np.where(ok_hi, p1_hi, np.inf))
                row_p1_max = np.maximum(np.where(ok_lo, p1_lo, -np.inf), np.where(ok_hi, p1_hi, -np.inf))

                f_p0_min = np.minimum.reduceat(row_p0_min, first_pos)
                f_p0_max = np.maximum.reduceat(row_p0_max, first_pos)
                f_p1_min = np.minimum.reduceat(row_p1_min, first_pos)
                f_p1_max = np.maximum.reduceat(row_p1_max, first_pos)
                f_good = np.isfinite(f_p0_min) & np.isfinite(f_p0_max)

                k_u = s_idx[uniq_f]
                mu_all = vis_m[k_u]
                fu_all = vis_f[k_u]
                vis[mu_all[~f_good], fu_all[~f_good]] = False

                fg_idx = np.flatnonzero(f_good)
                if fg_idx.size > 0:
                    mu_g = mu_all[fg_idx]
                    fu_g = fu_all[fg_idx]
                    valid_px[mu_g, fu_g] = px_per_f[fg_idx]
                    span_u[mu_g, fu_g] = np.clip(f_p0_max[fg_idx] - f_p0_min[fg_idx], 0.0, 1.0)
                    span_v[mu_g, fu_g] = np.clip(f_p1_max[fg_idx] - f_p1_min[fg_idx], 0.0, 1.0)

                    # Vectorized 3x3 sample extraction across ALL good faces at once!
                    fp_g = first_pos[fg_idx]
                    rc_g = row_cnts[fg_idx]
                    # 3 candidate row slots per face: first, mid, last
                    r0 = fp_g
                    r1 = fp_g + np.rint(0.5 * (rc_g - 1)).astype(np.int64)
                    r2 = fp_g + (rc_g - 1)
                    # Slot masks: r0 always valid; r1 valid if rc>=3; r2 valid if rc>=2
                    # Wait: for rc==2, original uses (0, 1) -> slots (r0, r2); for rc>=3 uses (r0, r1, r2)
                    row_slots = np.stack((r0, r1, r2), axis=1)  # (Kg, 3)
                    row_use = np.stack(
                        (np.ones(fg_idx.size, dtype=bool), rc_g >= 3, rc_g >= 2), axis=1
                    )  # (Kg, 3)

                    x0_s = vlo[row_slots]  # (Kg, 3)
                    x1_s = vhi[row_slots]
                    yy_s = vy[row_slots]
                    narrow_row = (x1_s - x0_s) < 1.5

                    # 3 horizontal points per row slot: (Kg, 3, 3) -> reshaped (Kg, 9)
                    xm_s = 0.5 * (x0_s + x1_s)
                    su_9 = np.stack((np.where(narrow_row, xm_s, x0_s), xm_s, x1_s), axis=2).reshape(fg_idx.size, 9)
                    sv_9 = np.repeat(yy_s, 3, axis=1)
                    s_valid_9 = np.stack(
                        (row_use, row_use & (~narrow_row), row_use & (~narrow_row)), axis=2
                    ).reshape(fg_idx.size, 9)

                    # Back-project all (Kg, 9) sample points in ONE vectorized matmul!
                    nf_g = normals[mu_g, fu_g]  # (Kg, 3)
                    pf_g = plane_p[mu_g, fu_g]  # (Kg,)
                    srx = (su_9 - cam.cx) * inv_fx
                    sry = (sv_9 - cam.cy) * inv_fy
                    sden = srx * nf_g[:, 0:1] + sry * nf_g[:, 1:2] + nf_g[:, 2:3]
                    st = pf_g[:, None] / np.where(s_valid_9 & (sden < -1e-6), sden, -1.0)
                    spts = np.empty((fg_idx.size, 9, 3), dtype=np.float64)
                    spts[:, :, 0] = srx * st - bc[0]
                    spts[:, :, 1] = sry * st - bc[1]
                    spts[:, :, 2] = st - bc[2]
                    sloc_g = np.matmul(spts, np.swapaxes(rot_axes[mu_g], -1, -2)) / dims[None, None, :]

                    # Pin exact face axis coordinate & clip
                    is_ax1 = fu_g == 0
                    is_ax0 = fu_g == 1
                    is_ax2 = fu_g == 2
                    sgn_g = signs[mu_g, fu_g]
                    if np.any(is_ax1):
                        sloc_g[is_ax1, :, 1] = 0.5 * sgn_g[is_ax1, None]
                    if np.any(is_ax0):
                        sloc_g[is_ax0, :, 0] = 0.5 * sgn_g[is_ax0, None]
                    if np.any(is_ax2):
                        sloc_g[is_ax2, :, 2] = 1.0
                    np.clip(sloc_g[:, :, 0], -0.5, 0.5, out=sloc_g[:, :, 0])
                    np.clip(sloc_g[:, :, 1], -0.5, 0.5, out=sloc_g[:, :, 1])
                    np.clip(sloc_g[:, :, 2], 0.0, 1.0, out=sloc_g[:, :, 2])

                    # Compact valid slots to the front 0..cnt-1 so slot_mask matches sample_counts
                    slot_order = np.argsort(~s_valid_9, axis=1, kind="stable")
                    kg_idx = np.arange(fg_idx.size, dtype=np.intp)[:, None]
                    sample_local[mu_g, fu_g] = sloc_g[kg_idx, slot_order]
                    sample_counts[mu_g, fu_g] = s_valid_9.sum(axis=1)

    return BatchedFaces(
        visible=vis,
        sign=signs,
        normal=normals,
        aperture_px=np.where(vis, aperture, 0.0),
        cos_incidence=np.where(vis, cos_inc, 0.0),
        valid_px=valid_px,
        span_u=span_u,
        span_v=span_v,
        window_disp_spread_px=win_spread,
        sample_local_coords=sample_local,
        sample_counts=sample_counts,
    )
