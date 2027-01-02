"""Input contracts, coordinate conventions, and validation for V21 next_view.

Coordinate & Rotation Contract
------------------------------
- Coordinate frame: Left-rectified camera frame in millimeters (mm):
    +X right, +Y down, +Z forward (optical axis).
- Stereo rig:
    Left optical center at (0, 0, 0);
    Right optical center at (+baseline_mm, 0, 0).
    u_L = fx * X / Z + cx
    v_L = fy * Y / Z + cy
    disparity d = fx * baseline_mm / Z + d_cx
    u_R = u_L - d,  v_R = v_L
- Box representation (canonical upright right-handed frame):
    axes = [e_L, e_W, e_H] (3x3 row-major unit vectors):
      e_L: long horizontal side direction (length L >= W)
      e_W: narrow horizontal side direction (width W)
      e_H: box vertical up axis pointing bottom -> top (e_H[1] < 0)
      det([e_L, e_W, e_H]) = +1
    bottom_center_mm: 3D center of the box footprint on the support plane.
    center_mm = bottom_center_mm + 0.5 * H * e_H.
- Rotation convention:
    Camera is static; box bottom center is approximately stationary;
    box rotates around up_axis (e_H) passing through bottom_center_mm.
    Signed relative angle `delta_deg` follows the right-hand rule around e_H:
      - delta_deg > 0: screen-right end moves AWAY from the camera (+Z),
                       screen-left end moves closer (away="right").
      - delta_deg < 0: screen-left end moves AWAY from the camera (+Z),
                       screen-right end moves closer (away="left").

Advisory Boundary
-----------------
This module outputs view-planning advice only. It NEVER issues a real
measurement pass, certification, or accuracy authorization.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Mapping, Sequence
import numpy as np


ROTATION_CONVENTION = (
    "left-rectified camera (x right, y down, z forward), mm; "
    "static camera, stationary box bottom center, right-hand rotation around "
    "up_axis (e_H, y<0): delta_deg > 0 pushes screen-right end away (+Z), "
    "delta_deg < 0 pushes screen-left end away (+Z)."
)


class ContractError(ValueError):
    """Raised when camera, model, or history inputs violate the contract."""

    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code
        self.message = message


@dataclass(frozen=True)
class CameraModel:
    fx: float
    fy: float
    cx: float
    cy: float
    baseline_mm: float
    d_cx: float = 0.0
    width: int = 640
    height: int = 480
    disp_min: float = 1.0
    disp_max: float = 94.0
    border_px: float = 8.0
    z_min_mm: float = 80.0
    win_half_x: float = 6.5
    win_half_y: float = 5.5
    right_x_pad: float = 0.5

    @property
    def midpoint_mm(self) -> np.ndarray:
        return np.array([0.5 * self.baseline_mm, 0.0, 0.0], dtype=np.float64)


@dataclass(frozen=True)
class BoxModel:
    """Canonical upright cuboid in left-rectified camera coordinates (mm)."""

    bottom_center_mm: np.ndarray  # (3,)
    dims_mm: np.ndarray  # (3,) -> (L, W, H) with L >= W > 0, H > 0
    axes: np.ndarray  # (3, 3) rows [e_L, e_W, e_H], right-handed, e_H[1] < 0

    @property
    def length_mm(self) -> float:
        return float(self.dims_mm[0])

    @property
    def width_mm(self) -> float:
        return float(self.dims_mm[1])

    @property
    def height_mm(self) -> float:
        return float(self.dims_mm[2])

    @property
    def up_axis(self) -> np.ndarray:
        return self.axes[2]

    @property
    def center_mm(self) -> np.ndarray:
        return self.bottom_center_mm + 0.5 * self.dims_mm[2] * self.axes[2]

    def corners_3d(self) -> np.ndarray:
        """Return 8 corners in deterministic bit order (bit0=H, bit1=W, bit2=L)."""
        L, W, H = self.dims_mm
        eL, eW, eH = self.axes
        pts = np.empty((8, 3), dtype=np.float64)
        for idx in range(8):
            sL = 0.5 if (idx & 4) else -0.5
            sW = 0.5 if (idx & 2) else -0.5
            sH = 1.0 if (idx & 1) else 0.0
            pts[idx] = self.bottom_center_mm + (sL * L) * eL + (sW * W) * eW + (sH * H) * eH
        return pts


@dataclass(frozen=True)
class HistoryView:
    """Observable historical view record (no ground truth or future images)."""

    box: BoxModel
    delta_from_current_deg: float
    quality: float = 1.0
    face_quality: dict[str, float] = field(default_factory=dict)
    usable: bool = True
    is_current: bool = False


@dataclass(frozen=True)
class PlannerConfig:
    # Search and physical robustness
    min_turn_deg: float = 15.0
    max_turn_deg: float = 65.0
    candidate_step_deg: float = 5.0
    path_step_deg: float = 1.0
    tolerance_deg: float = 5.0
    fallback_tolerance_deg: float = 2.5
    min_separation_deg: float = 15.0
    min_upright_neg_y: float = 0.35

    # Observation noise & pose-depth coupling priors
    sigma_edge_px: float = 1.0
    sigma_disp_px: float = 0.25
    slant_noise_gain: float = 0.35
    max_patches_per_face: float = 24.0
    pivot_slip_horiz_mm: float = 16.0
    pivot_slip_vert_mm: float = 2.5
    tilt_prior_deg: float = 1.5
    yaw_prior_deg: float = 1800.0  # effectively free per-view yaw
    regularization_rel: float = 0.50  # weak 50% prior only to keep empty/unobserved finite
    min_two_wall_cos: float = 0.16  # ~80.8 deg grazing guard to keep both walls trackable
    disp_slip_guard_px: float = 2.0  # extra disparity margin against hand-pivot slip

    # Objective weights
    weight_rms: float = 0.45
    weight_worst: float = 0.40
    weight_volume: float = 0.15
    robust_worst_blend: float = 0.55
    turn_tiebreak_weight: float = 1.5e-4

    # Decision policy thresholds (stop / reposition)
    min_views_before_stop: int = 2
    max_views: int = 3
    target_rel_std_edge: float = 0.014
    target_rel_std_height: float = 0.014
    target_rel_std_distance: float = 0.015
    min_marginal_gain: float = 0.22
    reposition_worst_rel_std: float = 0.055
    min_useful_aperture_px: float = 14.5
    min_reposition_disp_px: float = 10.0


def advisory_flags() -> dict[str, bool]:
    """Mandatory advisory-only markers; never authorize a real measurement."""
    return {
        "advisory_only": True,
        "diagnostic_only": True,
        "simulated": True,
        "metric_authorized": False,
        "accuracy_verified": False,
        "measurement_pass": False,
    }


def _finite_float(val: Any, name: str) -> float:
    try:
        out = float(val)
    except (TypeError, ValueError) as exc:
        raise ContractError("invalid_camera", f"{name} must be numeric") from exc
    if not np.isfinite(out):
        raise ContractError("invalid_camera", f"{name} must be finite")
    return out


def validate_camera(camera: CameraModel | Mapping[str, Any]) -> CameraModel:
    if isinstance(camera, CameraModel):
        cam = camera
    elif isinstance(camera, Mapping):
        required = ("fx", "fy", "cx", "cy", "baseline_mm")
        for key in required:
            if key not in camera:
                raise ContractError("invalid_camera", f"Missing required camera key: {key}")
        width = int(camera.get("width", 640))
        height = int(camera.get("height", 480))
        cam = CameraModel(
            fx=_finite_float(camera["fx"], "fx"),
            fy=_finite_float(camera["fy"], "fy"),
            cx=_finite_float(camera["cx"], "cx"),
            cy=_finite_float(camera["cy"], "cy"),
            baseline_mm=_finite_float(camera["baseline_mm"], "baseline_mm"),
            d_cx=_finite_float(camera.get("d_cx", 0.0), "d_cx"),
            width=width,
            height=height,
            disp_min=_finite_float(camera.get("disp_min", 1.0), "disp_min"),
            disp_max=_finite_float(camera.get("disp_max", 94.0), "disp_max"),
            border_px=_finite_float(camera.get("border_px", 8.0), "border_px"),
            z_min_mm=_finite_float(camera.get("z_min_mm", 80.0), "z_min_mm"),
            win_half_x=_finite_float(camera.get("win_half_x", 6.5), "win_half_x"),
            win_half_y=_finite_float(camera.get("win_half_y", 5.5), "win_half_y"),
            right_x_pad=_finite_float(camera.get("right_x_pad", 0.5), "right_x_pad"),
        )
    else:
        raise ContractError("invalid_camera", "camera must be a CameraModel or dict")

    if cam.fx <= 0.0 or cam.fy <= 0.0 or cam.baseline_mm <= 0.0:
        raise ContractError("invalid_camera", "fx, fy, and baseline_mm must be > 0")
    if cam.width < 64 or cam.height < 64:
        raise ContractError("invalid_camera", "image width and height must be >= 64")
    if cam.disp_min < 0.0 or cam.disp_max <= cam.disp_min:
        raise ContractError("invalid_camera", "require 0 <= disp_min < disp_max")
    if cam.border_px < 0.0 or 2.0 * cam.border_px >= min(cam.width, cam.height):
        raise ContractError("invalid_camera", "border_px out of range for image size")
    if cam.z_min_mm <= 0.0:
        raise ContractError("invalid_camera", "z_min_mm must be > 0")
    return cam


def _canonicalize_frame(
    bottom_center_mm: np.ndarray,
    dims_mm: np.ndarray,
    axes: np.ndarray,
    min_upright_neg_y: float = 0.35,
) -> BoxModel:
    bc = np.asarray(bottom_center_mm, dtype=np.float64).reshape(-1)
    dims = np.asarray(dims_mm, dtype=np.float64).reshape(-1)
    ax = np.asarray(axes, dtype=np.float64)
    if bc.shape != (3,) or not np.all(np.isfinite(bc)):
        raise ContractError("invalid_box", "bottom_center_mm must be finite (3,)")
    if dims.shape != (3,) or not np.all(np.isfinite(dims)) or np.any(dims <= 1e-3):
        raise ContractError("invalid_box", "dims_mm must be finite and > 0")
    if ax.shape != (3, 3) or not np.all(np.isfinite(ax)):
        raise ContractError("invalid_box", "axes must be finite (3, 3)")

    # Normalize rows and verify orthogonality
    norms = np.linalg.norm(ax, axis=1)
    if np.any(norms < 1e-6):
        raise ContractError("invalid_box", "axes contains near-zero vector")
    ax = ax / norms[:, None]
    gram = ax @ ax.T
    if np.max(np.abs(gram - np.eye(3))) > 2e-2:
        raise ContractError("invalid_box", "axes rows must be mutually orthogonal")

    # Polar orthogonalization for clean numerical precision
    u_svd, _, vt_svd = np.linalg.svd(ax)
    ax = u_svd @ vt_svd

    # Identify up axis if row 2 isn't already vertical; expect row 2 to be up
    eL, eW, eH = ax[0].copy(), ax[1].copy(), ax[2].copy()
    L, W, H = float(dims[0]), float(dims[1]), float(dims[2])

    # Ensure eH points upward (negative Y in camera frame)
    if eH[1] > 0.0:
        # Flipping eH requires shifting bottom_center if it was passed as bottom
        eH = -eH
    if -eH[1] < min_upright_neg_y:
        raise ContractError(
            "non_upright_box",
            f"up_axis[1]={eH[1]:.3f} is not sufficiently upright (need <= -{min_upright_neg_y:.2f})",
        )

    # Ensure L >= W
    if W > L + 1e-9:
        L, W = W, L
        eL, eW = eW, eL

    # Enforce right-handedness det([eL, eW, eH]) = +1
    if np.dot(np.cross(eL, eW), eH) < 0.0:
        eW = -eW

    out_axes = np.vstack((eL, eW, eH))
    out_dims = np.array([L, W, H], dtype=np.float64)
    return BoxModel(bottom_center_mm=bc.copy(), dims_mm=out_dims, axes=out_axes)


def parse_corners_to_box(
    corners: Any,
    *,
    min_upright_neg_y: float = 0.35,
) -> BoxModel:
    """Recover canonical BoxModel from any valid 8-corner cuboid ordering."""
    pts = np.asarray(corners, dtype=np.float64)
    if pts.shape != (8, 3) or not np.all(np.isfinite(pts)):
        raise ContractError("invalid_box", "corners must have finite shape (8, 3)")

    center = pts.mean(axis=0)
    rel = pts - center
    radii = np.linalg.norm(rel, axis=1)
    r_mean = float(radii.mean())
    if r_mean < 1e-2 or float(radii.max() - radii.min()) / r_mean > 3e-2:
        raise ContractError("invalid_box", "corners do not form a valid cuboid (unequal radii)")

    # Exact edge discovery invariant to vertex permutation and extreme aspect ratios:
    # From corner 0, exactly 3 of the 7 vectors to other corners are cuboid edges:
    # they are mutually orthogonal and their {0, 1}^3 sums reconstruct all 8 corners.
    p0 = pts[0]
    vecs = pts[1:] - p0[None, :]
    lens = np.linalg.norm(vecs, axis=1)
    if float(lens.min()) < 1e-3:
        raise ContractError("invalid_box", "corners contain duplicate points")
    units = vecs / lens[:, None]

    best_triple: tuple[int, int, int] | None = None
    best_err = float("inf")
    scale = max(1.0, float(lens.max()))
    for i in range(7):
        for j in range(i + 1, 7):
            if abs(float(np.dot(units[i], units[j]))) > 3e-2:
                continue
            for k in range(j + 1, 7):
                if (
                    abs(float(np.dot(units[i], units[k]))) > 3e-2
                    or abs(float(np.dot(units[j], units[k]))) > 3e-2
                ):
                    continue
                recon = np.empty((8, 3), dtype=np.float64)
                for m in range(8):
                    recon[m] = (
                        p0
                        + (vecs[i] if (m & 1) else 0.0)
                        + (vecs[j] if (m & 2) else 0.0)
                        + (vecs[k] if (m & 4) else 0.0)
                    )
                dists = np.linalg.norm(recon[:, None, :] - pts[None, :, :], axis=2)
                err = max(float(dists.min(axis=1).max()), float(dists.min(axis=0).max()))
                if err < best_err:
                    best_err = err
                    best_triple = (i, j, k)

    if best_triple is None or best_err > max(2.5e-2 * scale, 1.0):
        raise ContractError(
            "invalid_box",
            "corners do not form an orthogonal cuboid",
        )

    edges = [(float(lens[idx]), units[idx].copy()) for idx in best_triple]

    # Identify vertical axis by strongest alignment with camera Y
    up_idx = int(np.argmax([abs(e[1][1]) for e in edges]))
    H, eH = edges[up_idx]
    if eH[1] > 0.0:
        eH = -eH
    if -eH[1] < min_upright_neg_y:
        raise ContractError(
            "non_upright_box",
            f"recovered up_axis[1]={eH[1]:.3f} is not upright (need <= -{min_upright_neg_y:.2f})",
        )

    horiz = [edges[i] for i in range(3) if i != up_idx]
    horiz.sort(key=lambda pair: pair[0], reverse=True)
    L, eL = horiz[0]
    W, eW = horiz[1]

    # Deterministic orientation of eL for reproducibility when corners are unordered
    if abs(eL[0]) > 1e-6:
        if eL[0] < 0.0:
            eL = -eL
    elif eL[2] < 0.0:
        eL = -eL

    if np.dot(np.cross(eL, eW), eH) < 0.0:
        eW = -eW

    # Clean orthogonalization
    eH = eH / np.linalg.norm(eH)
    eL = eL - np.dot(eL, eH) * eH
    eL = eL / np.linalg.norm(eL)
    eW = np.cross(eH, eL)
    eW = eW / np.linalg.norm(eW)
    if np.dot(np.cross(eL, eW), eH) < 0.0:
        eW = -eW

    bottom_center = center - 0.5 * H * eH
    return BoxModel(
        bottom_center_mm=bottom_center,
        dims_mm=np.array([L, W, H], dtype=np.float64),
        axes=np.vstack((eL, eW, eH)),
    )


def parse_box_input(
    model: BoxModel | Mapping[str, Any] | np.ndarray,
    *,
    min_upright_neg_y: float = 0.35,
) -> tuple[BoxModel, float, dict[str, float]]:
    """Parse flexible model input into (BoxModel, current_quality, face_quality)."""
    cur_quality = 1.0
    face_quality: dict[str, float] = {}

    if isinstance(model, BoxModel):
        box = _canonicalize_frame(
            model.bottom_center_mm, model.dims_mm, model.axes, min_upright_neg_y
        )
        return box, cur_quality, face_quality

    if isinstance(model, np.ndarray):
        return parse_corners_to_box(model, min_upright_neg_y=min_upright_neg_y), 1.0, {}

    if not isinstance(model, Mapping):
        raise ContractError("invalid_box", "model must be BoxModel, dict, or (8, 3) corners array")

    if "quality" in model and model["quality"] is not None:
        cur_quality = float(np.clip(_finite_float(model["quality"], "quality"), 0.0, 1.0))
    if "face_quality" in model and isinstance(model["face_quality"], Mapping):
        for k, v in model["face_quality"].items():
            face_quality[str(k)] = float(np.clip(_finite_float(v, f"face_quality[{k}]"), 0.0, 1.0))

    if "corners" in model and model["corners"] is not None:
        box = parse_corners_to_box(model["corners"], min_upright_neg_y=min_upright_neg_y)
        return box, cur_quality, face_quality

    if "dims_mm" in model and ("bottom_center_mm" in model or "center_mm" in model):
        dims = np.asarray(model["dims_mm"], dtype=np.float64).reshape(-1)
        if dims.shape != (3,):
            raise ContractError("invalid_box", "dims_mm must have length 3 (L, W, H)")
        if "axes" in model and model["axes"] is not None:
            axes = np.asarray(model["axes"], dtype=np.float64)
        else:
            # Build upright axes from up_axis (default [0, -1, 0]) and yaw_deg (default 0)
            up = np.asarray(model.get("up_axis", [0.0, -1.0, 0.0]), dtype=np.float64).reshape(3)
            up_norm = float(np.linalg.norm(up))
            if not np.all(np.isfinite(up)) or up_norm < 1e-6:
                raise ContractError("invalid_box", "up_axis must be finite non-zero (3,)")
            up = up / up_norm
            if up[1] > 0.0:
                up = -up
            ref_x = np.array([1.0, 0.0, 0.0], dtype=np.float64)
            eL0 = ref_x - np.dot(ref_x, up) * up
            if np.linalg.norm(eL0) < 1e-6:
                ref_x = np.array([0.0, 0.0, 1.0], dtype=np.float64)
                eL0 = ref_x - np.dot(ref_x, up) * up
            eL0 = eL0 / np.linalg.norm(eL0)
            eW0 = np.cross(up, eL0)
            eW0 = eW0 / np.linalg.norm(eW0)
            yaw_rad = np.deg2rad(_finite_float(model.get("yaw_deg", 0.0), "yaw_deg"))
            c, s = float(np.cos(yaw_rad)), float(np.sin(yaw_rad))
            eL = c * eL0 + s * np.cross(up, eL0)
            eW = c * eW0 + s * np.cross(up, eW0)
            axes = np.vstack((eL, eW, up))

        eH_tmp = np.asarray(axes[2], dtype=np.float64)
        eH_tmp = eH_tmp / max(1e-12, float(np.linalg.norm(eH_tmp)))
        if eH_tmp[1] > 0.0:
            eH_tmp = -eH_tmp

        if "bottom_center_mm" in model and model["bottom_center_mm"] is not None:
            bc = np.asarray(model["bottom_center_mm"], dtype=np.float64)
        else:
            center = np.asarray(model["center_mm"], dtype=np.float64).reshape(3)
            bc = center - 0.5 * float(dims[2]) * eH_tmp

        box = _canonicalize_frame(bc, dims, axes, min_upright_neg_y)
        return box, cur_quality, face_quality

    raise ContractError(
        "invalid_box",
        "model dict must provide 'corners' or ('dims_mm' and 'bottom_center_mm'/'center_mm')",
    )


def parse_config(config: PlannerConfig | Mapping[str, Any] | None) -> PlannerConfig:
    if config is None:
        return PlannerConfig()
    if isinstance(config, PlannerConfig):
        return config
    if isinstance(config, Mapping):
        valid_fields = PlannerConfig.__dataclass_fields__
        kwargs: dict[str, Any] = {}
        for k, v in config.items():
            if k not in valid_fields:
                raise ContractError("invalid_config", f"Unknown config field: {k}")
            kwargs[k] = v
        return PlannerConfig(**kwargs)
    raise ContractError("invalid_config", "config must be PlannerConfig, dict, or None")
