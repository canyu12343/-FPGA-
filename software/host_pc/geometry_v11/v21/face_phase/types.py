"""Data types, constants, and configuration for OmniStereo V21 face_phase."""

from __future__ import annotations

from dataclasses import dataclass, field


# Six faces of a binary-indexed cuboid (8, 3):
#   bit 0 (+1): vertical UP (even -> odd)
#   bit 1 (+2): lateral axis 1
#   bit 2 (+4): lateral axis 2
# Tuple format: (face_id, name, axis, side, (i0, i1, i2, i3))
# Corner indices are in cyclic quad order so (i0 -> i1) and (i0 -> i3) are
# the two adjacent face edges spanning the quad.
FACE_DEFS: tuple[tuple[int, str, int, int, tuple[int, int, int, int]], ...] = (
    (0, "bottom",    0, 0, (0, 2, 6, 4)),
    (1, "top",       0, 1, (1, 3, 7, 5)),
    (2, "axis1_neg", 1, 0, (0, 4, 5, 1)),
    (3, "axis1_pos", 1, 1, (2, 6, 7, 3)),
    (4, "axis2_neg", 2, 0, (0, 2, 3, 1)),
    (5, "axis2_pos", 2, 1, (4, 6, 7, 5)),
)


@dataclass(frozen=True)
class FacePhaseConfig:
    """Pure geometric-photometric parameters (no scene labels, no learned weights)."""

    # Geometric visibility & interior safety margins
    min_z_mm: float = 20.0
    min_cos_incidence: float = 0.16
    base_patch_half_px: int = 7          # 15x15 at VGA; scales mildly with image width
    max_patch_half_px: int = 11          # 23x23 upper cap at 720p+
    base_edge_guard_px: float = 4.5      # Extra interior inset from projected face edges
    max_grid_per_axis: int = 8           # Cap candidate patches per face (<= 64)
    min_valid_patches: int = 5           # Minimum consensus patches for a trusted face

    # Local disparity search & trust limits (px)
    max_delta_px: float = 2.5            # Trusted constant residual range |delta_d| <= 2.5 px
    scan_radius_px: float = 6.0          # Wider coarse scan to detect large deviations & ambiguity
    scan_step_px: float = 0.5            # Coarse ZNCC step

    # Local texture, saturation, conditioning & similarity gates
    max_sat_fraction: float = 0.15       # Reject patches heavily clipped at 0 or 255
    min_smooth_std: float = 3.2          # Minimum lightly smoothed patch intensity std
    min_smooth_gx_rms: float = 2.0       # Minimum smoothed horizontal gradient RMS (epipolar cue)
    min_ortho_ratio: float = 0.38        # Minimum ||P_perp(R')|| / ||R'|| (rejects ramps)
    min_zncc: float = 0.76               # Minimum final affine-invariant ZNCC
    min_gain: float = 0.25               # Photometric gain alpha lower bound
    max_gain: float = 4.0                # Photometric gain alpha upper bound
    max_patch_sigma_px: float = 0.35     # Maximum single-patch Cramér-Rao uncertainty

    # Periodicity / repetitive-pattern rejection
    auto_max_lag_px: int = 20            # Base local horizontal self-ZNCC lag at VGA (scales gently)
    auto_valley_drop: float = 0.25       # Drop below 1.0 required before counting a rebound peak
    auto_rebound_max: float = 0.72       # Local self-ZNCC rebound >= this flags repetitive patch
    face_2d_auto_grid: int = 64          # Rectified (s, t) grid size for global 2D periodicity check
    face_2d_auto_max: float = 0.78       # Global 2D unwarped ZNCC rebound >= this rejects face
    cross_second_min_sep_px: float = 2.0 # Separation from main peak for secondary cross-peak check
    cross_second_margin: float = 0.13    # Reject if secondary peak >= main_peak - margin
    cross_second_ratio: float = 0.84     # Reject if secondary peak / main_peak >= ratio
    max_repetitive_fraction: float = 0.55  # Face-level veto if >= 55% of textured patches are repetitive

    # Gauss-Newton refinement
    gn_max_iters: int = 8
    gn_tol_px: float = 1e-4
    gn_max_step_px: float = 0.75
    gn_max_drift_from_coarse_px: float = 1.15

    # Face-level robust consensus
    min_inlier_fraction: float = 0.50
    max_face_mad_px: float = 0.45
    min_spatial_span_px: float = 10.0    # Prevent tiny single-spot clusters from speaking for whole face
    sigma_floor_px: float = 0.005


@dataclass(frozen=True)
class PatchObservation:
    """Single interior patch photometric disparity observation on one face."""

    u: float
    v: float
    s: float
    t: float
    d_model_px: float
    delta_d_px: float
    sigma_px: float
    zncc: float
    gain: float
    bias: float
    inlier: bool


@dataclass(frozen=True)
class FaceObservation:
    """Per-face photometric disparity residual (d_obs - d_model) and observability."""

    face_id: int
    name: str
    axis: int
    side: int
    corner_indices: tuple[int, int, int, int]
    visible: bool
    trusted: bool
    reason: str
    delta_d_px: float | None
    sigma_px: float | None
    mad_px: float | None
    n_candidates: int
    n_valid_patches: int
    n_inlier_patches: int
    mean_zncc: float | None
    cos_incidence: float
    disp_gradient_uv: tuple[float, float]
    plane_residual_grad_st: tuple[float, float] | None
    reject_counts: dict[str, int] = field(default_factory=dict)
    patches: tuple[PatchObservation, ...] = ()
