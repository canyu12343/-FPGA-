"""Analytical Q6 disparity noise simulator (no RTL required).

Simulates rectified left-eye uint16 Q6 disparity maps (`q = round(64 * d_meas)`
including `d_cx`, `0` for invalid) from exact analytical true disparity with
explicit, independently toggleable error mechanisms:
  1. Global systematic bias (`bias_px`, positive => measured disparity higher)
  2. Spatially correlated low-frequency bias / drift (`correlated_bias`)
  3. Texture-adaptive pixel matching noise (`pixel_noise`)
  4. Depth-discontinuity boundary contamination / foreground fattening (`boundary_contamination`)
  5. Stereo half-occlusion invalidation (`half_occlusion`)
  6. Random isolated + small-blob dropout (`random_dropout`)
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any

import cv2
import numpy as np


@dataclass(frozen=True)
class Q6NoiseConfig:
    enabled: bool = True
    correlated_bias: bool = True
    pixel_noise: bool = True
    boundary_contamination: bool = True
    half_occlusion: bool = True
    random_dropout: bool = True
    # Magnitudes (disparity pixels or probabilities)
    correlated_bias_sigma_px: float = 0.16
    correlated_length_px: float = 42.0
    pixel_noise_base_px: float = 0.07
    pixel_noise_lowtex_px: float = 0.28
    boundary_jump_px: float = 1.5
    boundary_band_px: int = 3
    boundary_bleed_prob: float = 0.55
    boundary_noise_px: float = 0.85
    dropout_base_rate: float = 0.015
    dropout_lowtex_rate: float = 0.10

    @classmethod
    def zero_noise(cls) -> "Q6NoiseConfig":
        return cls(
            enabled=False,
            correlated_bias=False,
            pixel_noise=False,
            boundary_contamination=False,
            half_occlusion=False,
            random_dropout=False,
        )

    def active_flags(self) -> dict[str, bool]:
        if not self.enabled:
            return {
                "enabled": False,
                "correlated_bias": False,
                "pixel_noise": False,
                "boundary_contamination": False,
                "half_occlusion": False,
                "random_dropout": False,
            }
        return {
            "enabled": True,
            "correlated_bias": bool(self.correlated_bias),
            "pixel_noise": bool(self.pixel_noise),
            "boundary_contamination": bool(self.boundary_contamination),
            "half_occlusion": bool(self.half_occlusion),
            "random_dropout": bool(self.random_dropout),
        }

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


def _low_texture_weight(left_u8: np.ndarray) -> np.ndarray:
    """Estimate local lack of horizontal texture in [0, 1] (1 = flat/low-texture)."""
    f = left_u8.astype(np.float32)
    gx = cv2.Sobel(f, cv2.CV_32F, 1, 0, ksize=3) * 0.25
    grad_energy = cv2.boxFilter(np.abs(gx), cv2.CV_32F, (7, 7), borderType=cv2.BORDER_REPLICATE)
    # Typical printed/floor mean |gx| is ~8-25; flat white box is ~0.5-3.5
    return np.clip(1.0 - grad_energy / 8.0, 0.0, 1.0)


def _smooth_random_field(
    rng: np.random.Generator,
    height: int,
    width: int,
    corr_len_px: float,
) -> np.ndarray:
    """Generate unit-variance spatially correlated 2D Gaussian field."""
    step = max(8.0, float(corr_len_px))
    gh = max(4, int(round(height / step)) + 2)
    gw = max(4, int(round(width / step)) + 2)
    coarse = rng.standard_normal((gh, gw)).astype(np.float32)
    field = cv2.resize(coarse, (width, height), interpolation=cv2.INTER_CUBIC)
    std = float(np.std(field))
    if std > 1e-6:
        field = field / np.float32(std)
    return field


def simulate_q6(
    disp_true_px: np.ndarray,
    left_u8: np.ndarray,
    half_occluded_left: np.ndarray,
    rng: np.random.Generator,
    *,
    bias_px: float = 0.0,
    config: Q6NoiseConfig | None = None,
) -> tuple[np.ndarray, np.ndarray, dict[str, Any]]:
    """Generate simulated uint16 Q6 disparity and boolean validity mask.

    Positive `bias_px` shifts measured disparity upward (`d_meas = d_true + bias_px + ...`).
    Invalid pixels are encoded as `q == 0` and `valid == False`.
    """
    cfg = Q6NoiseConfig() if config is None else config
    height, width = disp_true_px.shape
    finite = np.isfinite(disp_true_px) & (disp_true_px > 0.0)
    d_true = np.where(finite, disp_true_px, 0.0).astype(np.float64)

    d_meas = d_true + float(bias_px)
    valid = finite.copy()

    stats: dict[str, Any] = {
        "flags": cfg.active_flags(),
        "bias_px": float(bias_px),
        "correlated_bias_mean_px": 0.0,
        "correlated_bias_std_px": 0.0,
        "boundary_affected_px": 0,
        "half_occluded_px": 0,
        "dropout_px": 0,
    }

    if cfg.enabled:
        lowtex = _low_texture_weight(left_u8)

        # 1. Spatially correlated low-frequency bias / drift
        if cfg.correlated_bias and cfg.correlated_bias_sigma_px > 0.0:
            scale = max(1.0, width / 640.0)
            corr_field = _smooth_random_field(rng, height, width, cfg.correlated_length_px * scale)
            corr_bias = corr_field.astype(np.float64) * float(cfg.correlated_bias_sigma_px)
            d_meas += corr_bias
            if np.any(finite):
                stats["correlated_bias_mean_px"] = float(corr_bias[finite].mean())
                stats["correlated_bias_std_px"] = float(corr_bias[finite].std())

        # 2. Texture-adaptive pixel noise
        if cfg.pixel_noise:
            sigma = (
                float(cfg.pixel_noise_base_px)
                + lowtex.astype(np.float64) * float(cfg.pixel_noise_lowtex_px)
            )
            d_meas += rng.standard_normal((height, width)) * sigma

        # 3. Boundary contamination (foreground fattening + silhouette blending)
        if cfg.boundary_contamination and cfg.boundary_band_px > 0:
            ksize = 2 * int(cfg.boundary_band_px) + 1
            kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (ksize, ksize))
            d_f32 = d_true.astype(np.float32)
            d_dil = cv2.dilate(d_f32, kernel, borderType=cv2.BORDER_REPLICATE).astype(np.float64)
            d_ero = cv2.erode(d_f32, kernel, borderType=cv2.BORDER_REPLICATE).astype(np.float64)

            jump = float(cfg.boundary_jump_px)
            bg_near_fg = finite & ((d_dil - d_true) > jump)
            fg_near_bg = finite & ((d_true - d_ero) > jump)

            # Spatially correlated bleed mask (mimics matching-window fattening patches)
            bleed_field = _smooth_random_field(rng, height, width, 7.0)
            # Threshold Gaussian field so roughly `boundary_bleed_prob` of band pixels bleed
            p_bleed = float(np.clip(cfg.boundary_bleed_prob, 0.0, 1.0))
            if p_bleed >= 1.0:
                bleed_sel = bg_near_fg
            elif p_bleed <= 0.0:
                bleed_sel = np.zeros_like(bg_near_fg)
            else:
                # Approximate inverse normal CDF via quantile on this field
                thresh = float(np.quantile(bleed_field, 1.0 - p_bleed))
                bleed_sel = bg_near_fg & (bleed_field >= thresh)

            if np.any(bleed_sel):
                n_b = int(np.count_nonzero(bleed_sel))
                alpha = rng.uniform(0.35, 1.0, size=n_b)
                d_meas[bleed_sel] = (
                    (1.0 - alpha) * d_meas[bleed_sel]
                    + alpha * (d_dil[bleed_sel] + float(bias_px))
                    + rng.normal(0.0, 0.35 * float(cfg.boundary_noise_px), size=n_b)
                )

            if np.any(fg_near_bg):
                n_f = int(np.count_nonzero(fg_near_bg))
                mix = rng.uniform(0.0, 0.35, size=n_f)
                d_meas[fg_near_bg] = (
                    (1.0 - mix) * d_meas[fg_near_bg]
                    + mix * (d_ero[fg_near_bg] + float(bias_px))
                    + rng.normal(0.0, float(cfg.boundary_noise_px), size=n_f)
                )

            stats["boundary_affected_px"] = int(np.count_nonzero(bleed_sel | fg_near_bg))

        # 4. Stereo half-occlusion invalidation
        if cfg.half_occlusion:
            ho_mask = valid & half_occluded_left
            stats["half_occluded_px"] = int(np.count_nonzero(ho_mask))
            valid &= ~ho_mask

        # 5. Random dropout (isolated pixels + small texture-dependent blobs)
        if cfg.random_dropout:
            p_drop = np.clip(
                float(cfg.dropout_base_rate) + lowtex * float(cfg.dropout_lowtex_rate),
                0.0,
                0.85,
            )
            iso_drop = rng.random((height, width)) < (0.45 * p_drop)
            # Small correlated dropout patches
            blob_seed = rng.random((height, width)) < (0.045 * p_drop)
            blob_drop = cv2.dilate(
                blob_seed.astype(np.uint8),
                cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)),
            ).astype(bool)
            drop_mask = valid & (iso_drop | blob_drop)
            stats["dropout_px"] = int(np.count_nonzero(drop_mask))
            valid &= ~drop_mask

    # Quantize to uint16 Q6: q == 0 iff ~valid
    q_round = np.rint(d_meas * 64.0)
    valid &= np.isfinite(q_round) & (q_round >= 1.0) & (q_round <= 65535.0)
    q_u16 = np.where(valid, np.clip(q_round, 1.0, 65535.0), 0.0).astype(np.uint16)

    q_u16 = np.ascontiguousarray(q_u16)
    valid = np.ascontiguousarray(valid.astype(bool))
    return q_u16, valid, stats
