"""Pure in-memory synthetic unit tests and quantitative benchmark for face_phase.

Strictly enforces:
  - CPU single-process, single-thread (NumPy/BLAS + OpenCV)
  - Low process priority (Windows BELOW_NORMAL_PRIORITY_CLASS)
  - Available physical RAM guard (>= 1.7 GiB before execution)
  - Peak working set < 260 MiB
  - Pure in-memory synthetic data (no files written, no real data/images read)
  - Nominal short baseline 30.185 mm, VGA fx=613.25 and 720p fx=1060
"""

from __future__ import annotations

import os

# Enforce single-threaded numerical libraries BEFORE importing numpy / cv2
os.environ["OMP_NUM_THREADS"] = "1"
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["MKL_NUM_THREADS"] = "1"
os.environ["NUMEXPR_NUM_THREADS"] = "1"
os.environ["VECLIB_MAXIMUM_THREADS"] = "1"

import ctypes
import dataclasses
import math
import sys
import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np

cv2.setNumThreads(1)
try:
    cv2.ocl.setUseOpenCL(False)
except Exception:
    pass

# Resolve repo roots strictly inside D:\FPGA
_THIS_FILE = Path(__file__).resolve()
_REPO_ROOT = _THIS_FILE.parents[3]
_HOST_PC = _REPO_ROOT / "software" / "host_pc"
_VERIFY_ROOT = _REPO_ROOT / "verification"
for _p in (str(_HOST_PC), str(_VERIFY_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from geometry_v11.v21.face_phase import (
    FACE_DEFS,
    FaceObservation,
    FacePhaseConfig,
    PatchObservation,
    observe,
)
from v21_verify.virtual_rig import default_camera, scene as vr_scene
from v21_verify.virtual_rig.geometry import build_scene_geometry
from v21_verify.virtual_rig.render import render_stereo_scene
from v21_verify.virtual_rig.textures import make_box_face_textures, make_floor_texture

# Nominal camera presets from specification
BASELINE_MM = 30.185
VGA_SPEC = dict(width=640, height=480, fx=613.25, fy=613.25, baseline_mm=BASELINE_MM, d_cx=6.0)
HD_SPEC = dict(width=1280, height=720, fx=1060.0, fy=1060.0, baseline_mm=BASELINE_MM, d_cx=12.0)

MIN_AVAIL_RAM_GIB = 1.7
MAX_PEAK_RSS_MIB = 260.0


class _MEMORYSTATUSEX(ctypes.Structure):
    _fields_ = [
        ("dwLength", ctypes.c_ulong),
        ("dwMemoryLoad", ctypes.c_ulong),
        ("ullTotalPhys", ctypes.c_ulonglong),
        ("ullAvailPhys", ctypes.c_ulonglong),
        ("ullTotalPageFile", ctypes.c_ulonglong),
        ("ullAvailPageFile", ctypes.c_ulonglong),
        ("ullTotalVirtual", ctypes.c_ulonglong),
        ("ullAvailVirtual", ctypes.c_ulonglong),
        ("ullAvailExtendedVirtual", ctypes.c_ulonglong),
    ]


class _PROCESS_MEMORY_COUNTERS(ctypes.Structure):
    _fields_ = [
        ("cb", ctypes.c_ulong),
        ("PageFaultCount", ctypes.c_ulong),
        ("PeakWorkingSetSize", ctypes.c_size_t),
        ("WorkingSetSize", ctypes.c_size_t),
        ("QuotaPeakPagedPoolUsage", ctypes.c_size_t),
        ("QuotaPagedPoolUsage", ctypes.c_size_t),
        ("QuotaPeakNonPagedPoolUsage", ctypes.c_size_t),
        ("QuotaNonPagedPoolUsage", ctypes.c_size_t),
        ("PagefileUsage", ctypes.c_size_t),
        ("PeakPagefileUsage", ctypes.c_size_t),
    ]


def _set_low_priority() -> None:
    if sys.platform == "win32":
        BELOW_NORMAL_PRIORITY_CLASS = 0x00004000
        k32 = ctypes.windll.kernel32
        k32.GetCurrentProcess.restype = ctypes.c_void_p
        k32.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
        k32.SetPriorityClass.restype = ctypes.c_int
        handle = k32.GetCurrentProcess()
        k32.SetPriorityClass(handle, BELOW_NORMAL_PRIORITY_CLASS)


def _avail_phys_gib() -> float:
    if sys.platform != "win32":
        return 99.0
    ms = _MEMORYSTATUSEX()
    ms.dwLength = ctypes.sizeof(_MEMORYSTATUSEX)
    ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(ms))
    return float(ms.ullAvailPhys) / float(1024 ** 3)


def _peak_rss_mib() -> float:
    if sys.platform != "win32":
        return 0.0
    pmc = _PROCESS_MEMORY_COUNTERS()
    pmc.cb = ctypes.sizeof(_PROCESS_MEMORY_COUNTERS)
    k32 = ctypes.windll.kernel32
    k32.GetCurrentProcess.restype = ctypes.c_void_p
    psapi = ctypes.windll.psapi
    psapi.GetProcessMemoryInfo.argtypes = [ctypes.c_void_p, ctypes.POINTER(_PROCESS_MEMORY_COUNTERS), ctypes.c_ulong]
    psapi.GetProcessMemoryInfo.restype = ctypes.c_int
    handle = k32.GetCurrentProcess()
    psapi.GetProcessMemoryInfo(handle, ctypes.byref(pmc), pmc.cb)
    return float(pmc.PeakWorkingSetSize) / float(1024 ** 2)


def _check_memory_guard() -> None:
    avail = _avail_phys_gib()
    if avail < MIN_AVAIL_RAM_GIB:
        raise RuntimeError(
            f"PAUSED: available physical memory {avail:.3f} GiB < {MIN_AVAIL_RAM_GIB:.2f} GiB threshold"
        )


def _render_custom_box_scene(
    *,
    seed: int,
    cam_spec: dict[str, Any],
    distance_mm: float = 900.0,
    yaw_deg: float = 34.0,
    pitch_deg: float = 32.0,
    roll_deg: float = 0.0,
    dims_mm: tuple[float, float, float] = (260.0, 170.0, 180.0),
    box_textures: dict[str, np.ndarray] | None = None,
    material: str = "print",
    inject_disp_px: float = 0.0,
    right_gain: float = 1.0,
    right_bias: float = 0.0,
    sensor_noise_std: float = 1.0,
    blur_sigma_px: float = 0.45,
    aa_samples: int = 2,
) -> tuple[np.ndarray, dict[str, Any], tuple[np.ndarray, np.ndarray], dict[str, Any]]:
    """Render an exact physical 3D dual-eye scene with controllable disparity injection and exposure."""
    ss = np.random.SeedSequence(int(seed))
    rng_tex, rng_render = [np.random.default_rng(c) for c in ss.spawn(2)]

    cam_model = default_camera(**cam_spec)
    # Exact analytical disparity injection via right principal point offset:
    # d_true = fx*B/Z + (d_cx + inject_disp_px) = d_model + inject_disp_px
    cam_render = dict(cam_model)
    cam_render["d_cx"] = float(cam_model["d_cx"]) + float(inject_disp_px)

    target, n_true, h_true, e_x_w, e_z_w = build_scene_geometry(
        distance_mm=distance_mm,
        yaw_deg=yaw_deg,
        dims_mm=dims_mm,
        cam_true=cam_render,
        pitch_deg=pitch_deg,
        roll_deg=roll_deg,
    )

    floor_tex = make_floor_texture(rng_tex, size=256)
    if box_textures is None:
        face_sizes = {f.name: (f.len1, f.len2) for f in target.faces}
        box_textures = make_box_face_textures(rng_tex, material=material, face_sizes_mm=face_sizes, base_res=320)

    rendered = render_stereo_scene(
        cam_true=cam_render,
        n_true=n_true,
        h_true=h_true,
        e_x_w=e_x_w,
        e_z_w=e_z_w,
        target=target,
        occluder=None,
        floor_tex=floor_tex,
        box_textures=box_textures,
        occ_textures=None,
        rng=rng_render,
        aa_samples=aa_samples,
        blur_sigma_px=blur_sigma_px,
        dof_strength=0.08,
        sensor_noise_std=sensor_noise_std,
    )

    left_u8 = rendered.left_u8
    right_u8 = rendered.right_u8
    if right_gain != 1.0 or right_bias != 0.0:
        rf = right_u8.astype(np.float32) * np.float32(right_gain) + np.float32(right_bias)
        right_u8 = np.ascontiguousarray(np.clip(np.rint(rf), 0.0, 255.0).astype(np.uint8))

    meta = {
        "target": target,
        "rendered": rendered,
        "cam_render": cam_render,
    }
    return target.corners.copy(), cam_model, (left_u8, right_u8), meta


def _make_special_textures(kind: str, period_cycles: float = 12.0, res: int = 256) -> dict[str, np.ndarray]:
    """Generate procedural albedo maps for negative/control tests (constant, ramp, repetitive)."""
    names = ("bottom", "top", "u_neg", "u_pos", "v_neg", "v_pos")
    yy, xx = np.mgrid[0:res, 0:res].astype(np.float32) / float(res)
    out: dict[str, np.ndarray] = {}
    for name in names:
        if kind == "constant":
            tex = np.full((res, res), 0.62, dtype=np.float32)
        elif kind == "ramp":
            tex = (0.30 + 0.55 * xx).astype(np.float32)
        elif kind == "horiz_stripes":
            # Strong vertical variation, zero horizontal variation -> unobservable disparity
            tex = (0.55 + 0.30 * np.sin(2.0 * np.pi * period_cycles * yy)).astype(np.float32)
        elif kind == "vert_sine":
            tex = (0.55 + 0.30 * np.sin(2.0 * np.pi * period_cycles * xx)).astype(np.float32)
        elif kind == "vert_square":
            s = np.sin(2.0 * np.pi * period_cycles * xx)
            tex = np.where(s >= 0.0, 0.80, 0.25).astype(np.float32)
            tex = cv2.GaussianBlur(tex, (0, 0), sigmaX=0.8)
        elif kind == "checker":
            sx = np.sin(2.0 * np.pi * period_cycles * xx)
            sy = np.sin(2.0 * np.pi * period_cycles * yy)
            tex = np.where((sx * sy) >= 0.0, 0.82, 0.24).astype(np.float32)
            tex = cv2.GaussianBlur(tex, (0, 0), sigmaX=0.8)
        elif kind == "diag_stripes":
            tex = (0.55 + 0.30 * np.sin(2.0 * np.pi * period_cycles * (xx + 0.65 * yy))).astype(np.float32)
        elif kind == "barcode_repeat":
            # Repeating multi-bar motif every 1/period_cycles
            phase = np.mod(xx * period_cycles, 1.0)
            tex = np.where((phase < 0.22) | ((phase >= 0.42) & (phase < 0.60)), 0.18, 0.84).astype(np.float32)
            tex = cv2.GaussianBlur(tex, (0, 0), sigmaX=0.7)
        else:
            raise ValueError(f"Unknown special texture kind={kind!r}")
        out[name] = np.clip(tex, 0.08, 0.92).astype(np.float32)
    return out


# ---------------------------------------------------------------------------
# Individual verification tests
# ---------------------------------------------------------------------------


def test_contract_and_no_width_height() -> dict[str, Any]:
    corners, cam_full, eyes, _ = _render_custom_box_scene(seed=101, cam_spec=VGA_SPEC, yaw_deg=35.0)
    # Strip width and height from cam to verify requirement "有时无 width/height"
    cam_min = {k: cam_full[k] for k in ("fx", "fy", "cx", "cy", "baseline_mm", "d_cx")}

    res = observe(corners, cam_min, eyes)
    assert isinstance(res, tuple) and len(res) == 6, f"Expected 6 FaceObservation, got {len(res)}"

    # Check exact corner indices and forbidden fields
    forbidden_tokens = ("dim", "length", "width", "height", "volume", "publish", "release", "approve")
    face_fields = {f.name for f in dataclasses.fields(FaceObservation)}
    patch_fields = {f.name for f in dataclasses.fields(PatchObservation)}
    for fname in face_fields | patch_fields:
        for tok in forbidden_tokens:
            assert tok not in fname.lower(), f"Forbidden field token {tok!r} in {fname!r}"

    vis_count = 0
    trusted_count = 0
    for fobs, (_, _, _, _, expected_cids) in zip(res, FACE_DEFS):
        assert fobs.corner_indices == expected_cids
        assert fobs.patches == ()  # default return_patches=False
        if not fobs.visible:
            assert not fobs.trusted and fobs.reason == "back_facing" and fobs.delta_d_px is None
        else:
            vis_count += 1
            if fobs.trusted:
                trusted_count += 1
                assert fobs.reason == "ok"
                assert fobs.delta_d_px is not None and math.isfinite(fobs.delta_d_px)
                assert fobs.sigma_px is not None and fobs.sigma_px > 0.0
                assert fobs.n_inlier_patches >= 5

    assert vis_count == 3, f"Expected 3 visible faces at yaw=35, got {vis_count}"
    assert trusted_count >= 2, f"Expected >=2 trusted textured faces, got {trusted_count}"
    return {"visible_faces": vis_count, "trusted_faces": trusted_count}


def test_zero_bias_and_pm025_injection() -> dict[str, Any]:
    """Verify 0.0 px, +0.25 px, and -0.25 px injected disparity shifts across VGA & 720p."""
    summary: dict[str, Any] = {}
    for label, spec in (("VGA_613", VGA_SPEC), ("720p_1060", HD_SPEC)):
        for inj in (0.0, +0.25, -0.25):
            errs: list[float] = []
            z_scores: list[float] = []
            n_faces_trusted = 0
            n_faces_visible = 0
            for idx, yaw in enumerate((24.0, 38.0, 52.0)):
                corners, cam, eyes, _ = _render_custom_box_scene(
                    seed=200 + idx * 17 + (0 if label == "VGA_613" else 500),
                    cam_spec=spec,
                    yaw_deg=yaw,
                    pitch_deg=34.0,
                    inject_disp_px=inj,
                )
                obs = observe(corners, cam, eyes)
                for f in obs:
                    if f.visible:
                        n_faces_visible += 1
                    if f.trusted:
                        n_faces_trusted += 1
                        assert f.delta_d_px is not None and f.sigma_px is not None
                        err = f.delta_d_px - inj
                        errs.append(err)
                        z_scores.append(abs(err) / f.sigma_px)

            assert n_faces_trusted >= 6, f"{label} inj={inj}: too few trusted faces ({n_faces_trusted})"
            arr = np.array(errs, dtype=np.float64)
            mean_bias = float(arr.mean())
            mae = float(np.mean(np.abs(arr)))
            max_abs = float(np.max(np.abs(arr)))
            rmse = float(np.sqrt(np.mean(arr * arr)))

            # Tight accuracy criteria
            assert abs(mean_bias) < 0.030, f"{label} inj={inj}: mean_bias={mean_bias:.4f} too large"
            assert mae < 0.035, f"{label} inj={inj}: MAE={mae:.4f} too large"
            assert max_abs < 0.080, f"{label} inj={inj}: max_abs={max_abs:.4f} too large"

            key = f"{label}_inj{inj:+.2f}"
            summary[key] = {
                "n_trusted": n_faces_trusted,
                "n_visible": n_faces_visible,
                "mean_bias_px": round(mean_bias, 4),
                "mae_px": round(mae, 4),
                "rmse_px": round(rmse, 4),
                "max_abs_px": round(max_abs, 4),
                "median_z": round(float(np.median(z_scores)), 2),
            }
    return summary


def test_3d_corner_drift_recovery() -> dict[str, Any]:
    """Shift estimated corners in Z (creating a real ~0.25 px model disparity error) and verify sign & magnitude."""
    results: dict[str, Any] = {}
    for label, spec in (("VGA_613", VGA_SPEC), ("720p_1060", HD_SPEC)):
        corners_true, cam, eyes, meta = _render_custom_box_scene(
            seed=333 if label == "VGA_613" else 334,
            cam_spec=spec,
            distance_mm=900.0,
            yaw_deg=35.0,
            pitch_deg=34.0,
        )
        # Compute Z shift that changes average disparity by ~ -0.25 px (model farther -> d_obs - d_model = +0.25 px)
        z_mean = float(corners_true[:, 2].mean())
        # d = fx*B/Z => dd/dZ = -fx*B/Z^2 => dZ = +0.25 * Z^2 / (fx*B)
        dz_mm = 0.25 * (z_mean * z_mean) / (float(cam["fx"]) * float(cam["baseline_mm"]))
        corners_est = corners_true.copy()
        corners_est[:, 2] += dz_mm

        obs = observe(corners_est, cam, eyes, return_patches=True)
        disp_true = meta["rendered"].disp_true_px
        face_errs: list[float] = []
        for f in obs:
            if not f.trusted:
                continue
            assert f.delta_d_px is not None
            # Exact ground-truth (d_true - d_model) averaged over the face's inlier patch centers
            inliers = [p for p in f.patches if p.inlier]
            gt_dds = [float(disp_true[int(round(p.v)), int(round(p.u))]) - p.d_model_px for p in inliers]
            expected_dd = float(np.median(gt_dds))
            face_errs.append(f.delta_d_px - expected_dd)

        assert len(face_errs) >= 2
        mae = float(np.mean(np.abs(face_errs)))
        assert mae < 0.035, f"{label} 3D Z-drift MAE={mae:.4f} too large"
        results[label] = {"dz_mm": round(dz_mm, 2), "n_trusted": len(face_errs), "mae_px": round(mae, 4)}
    return results


def test_exposure_and_slant() -> dict[str, Any]:
    """Combined strong brightness/contrast mismatch + heavily slanted/tilted faces + ±0.25 px shift."""
    cases = [
        ("VGA_bright_slant60", VGA_SPEC, 60.0, 28.0, 6.0, 1.35, +22.0, +0.25),
        ("VGA_dark_slant55", VGA_SPEC, 55.0, 42.0, -7.0, 0.68, -14.0, -0.25),
        ("720p_bright_slant62", HD_SPEC, 62.0, 30.0, 5.0, 1.40, +18.0, -0.25),
        ("720p_dark_slant58", HD_SPEC, 58.0, 40.0, -6.0, 0.65, -16.0, +0.25),
    ]
    summary: dict[str, Any] = {}
    for idx, (name, spec, yaw, pitch, roll, gain, bias, inj) in enumerate(cases):
        corners, cam, eyes, _ = _render_custom_box_scene(
            seed=410 + idx * 13,
            cam_spec=spec,
            distance_mm=850.0,
            yaw_deg=yaw,
            pitch_deg=pitch,
            roll_deg=roll,
            inject_disp_px=inj,
            right_gain=gain,
            right_bias=bias,
        )
        obs = observe(corners, cam, eyes)
        trusted = [f for f in obs if f.trusted]
        assert len(trusted) >= 2, f"{name}: expected >=2 trusted faces under slant+exposure, got {len(trusted)}"
        errs = [float(f.delta_d_px) - inj for f in trusted if f.delta_d_px is not None]
        max_slope = max(math.hypot(f.disp_gradient_uv[0], f.disp_gradient_uv[1]) for f in trusted)
        mae = float(np.mean(np.abs(errs)))
        max_abs = float(np.max(np.abs(errs)))
        assert mae < 0.045, f"{name}: MAE={mae:.4f} too large"
        assert max_abs < 0.090, f"{name}: max_abs={max_abs:.4f} too large"
        summary[name] = {
            "n_trusted": len(trusted),
            "mae_px": round(mae, 4),
            "max_abs_px": round(max_abs, 4),
            "max_disp_slope": round(max_slope, 4),
        }
    return summary


def test_constant_and_low_texture_rejection() -> dict[str, Any]:
    """Constant color, noisy constant, linear shading ramp, horizontal stripes, and white box -> 0 false accepts."""
    false_accepts = 0
    total_visible = 0
    reasons: dict[str, int] = {}

    scenarios = [
        ("constant_vga", VGA_SPEC, "constant", 1.0, 34.0),
        ("constant_noisy_vga", VGA_SPEC, "constant", 3.0, 34.0),
        ("constant_720p", HD_SPEC, "constant", 1.5, 40.0),
        ("ramp_vga", VGA_SPEC, "ramp", 1.0, 30.0),
        ("ramp_720p", HD_SPEC, "ramp", 1.0, 42.0),
        ("horiz_stripes_vga", VGA_SPEC, "horiz_stripes", 1.0, 32.0),
    ]
    for idx, (name, spec, kind, noise, yaw) in enumerate(scenarios):
        tex = _make_special_textures(kind, period_cycles=14.0)
        corners, cam, eyes, _ = _render_custom_box_scene(
            seed=510 + idx,
            cam_spec=spec,
            yaw_deg=yaw,
            box_textures=tex,
            sensor_noise_std=noise,
            aa_samples=1,
        )
        obs = observe(corners, cam, eyes)
        for f in obs:
            if f.visible:
                total_visible += 1
                reasons[f.reason] = reasons.get(f.reason, 0) + 1
                if f.trusted:
                    false_accepts += 1

    # Also test virtual_rig matte 'white' material across VGA & 720p
    for idx, spec in enumerate((VGA_SPEC, HD_SPEC)):
        vr_obs, vr_truth = vr_scene(
            seed=560 + idx,
            width=spec["width"],
            height=spec["height"],
            baseline_mm=spec["baseline_mm"],
            fx=spec["fx"],
            fy=spec["fy"],
            d_cx=spec["d_cx"],
            distance_mm=900.0,
            yaw_deg=36.0,
            material="white",
            q6_noise=False,
        )
        obs = observe(vr_truth["corners"], vr_obs["cam"], vr_obs["eyes"])
        for f in obs:
            if f.visible:
                total_visible += 1
                reasons[f.reason] = reasons.get(f.reason, 0) + 1
                if f.trusted:
                    false_accepts += 1

    assert false_accepts == 0, f"Low-texture false acceptances={false_accepts}/{total_visible}, reasons={reasons}"
    return {"total_visible": total_visible, "false_accepts": false_accepts, "reasons": reasons}


def test_repetitive_pattern_rejection() -> dict[str, Any]:
    """Vertical sine/square stripes, checkerboard, diagonal stripes, repeating barcode -> 0 false accepts."""
    false_accepts = 0
    total_visible = 0
    reasons: dict[str, int] = {}

    scenarios = [
        ("sine_p8_vga", VGA_SPEC, "vert_sine", 16.0, 22.0, 0.0),
        ("sine_p14_vga", VGA_SPEC, "vert_sine", 9.0, 38.0, +0.25),
        ("square_vga", VGA_SPEC, "vert_square", 12.0, 32.0, 0.0),
        ("checker_vga", VGA_SPEC, "checker", 10.0, 36.0, -0.25),
        ("diag_vga", VGA_SPEC, "diag_stripes", 12.0, 42.0, 0.0),
        ("barcode_vga", VGA_SPEC, "barcode_repeat", 10.0, 28.0, +0.25),
        ("sine_720p", HD_SPEC, "vert_sine", 14.0, 34.0, 0.0),
        ("checker_720p", HD_SPEC, "checker", 12.0, 44.0, +0.25),
        ("diag_720p", HD_SPEC, "diag_stripes", 14.0, 30.0, -0.25),
    ]
    for idx, (name, spec, kind, cycles, yaw, inj) in enumerate(scenarios):
        tex = _make_special_textures(kind, period_cycles=cycles, res=320)
        corners, cam, eyes, _ = _render_custom_box_scene(
            seed=610 + idx,
            cam_spec=spec,
            distance_mm=880.0,
            yaw_deg=yaw,
            box_textures=tex,
            inject_disp_px=inj,
            aa_samples=1,
        )
        obs = observe(corners, cam, eyes)
        for f in obs:
            if f.visible:
                total_visible += 1
                reasons[f.reason] = reasons.get(f.reason, 0) + 1
                if f.trusted:
                    false_accepts += 1

    assert false_accepts == 0, f"Repetitive pattern false acceptances={false_accepts}/{total_visible}, reasons={reasons}"
    return {"total_visible": total_visible, "false_accepts": false_accepts, "reasons": reasons}


def test_edge_contamination_and_occlusion() -> dict[str, Any]:
    """Verify resistance to boundary contamination and foreground occlusion."""
    # Part A: Corrupt a 5-px silhouette/crease rim band in the right eye while injecting +0.25 px
    corners, cam, (left_u8, right_u8), meta = _render_custom_box_scene(
        seed=701,
        cam_spec=VGA_SPEC,
        yaw_deg=35.0,
        inject_disp_px=+0.25,
    )
    fid_r = meta["rendered"].face_id_right
    right_corrupt = right_u8.copy()
    # Dilate all face boundary transitions in right eye by 4 px and fill with high-contrast clutter
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    edge_band = np.zeros_like(fid_r, dtype=bool)
    for fid in range(1, 7):
        m = (fid_r == fid).astype(np.uint8)
        if np.any(m):
            ero = cv2.erode(m, kernel)
            edge_band |= (m > 0) & (ero == 0)
    rng = np.random.default_rng(701)
    right_corrupt[edge_band] = rng.integers(0, 255, size=int(np.count_nonzero(edge_band)), dtype=np.uint8)

    obs_edge = observe(corners, cam, (left_u8, right_corrupt))
    trusted_edge = [f for f in obs_edge if f.trusted]
    assert len(trusted_edge) >= 2, f"Expected >=2 clean interior faces despite edge corruption, got {len(trusted_edge)}"
    edge_errs = [abs(float(f.delta_d_px) - 0.25) for f in trusted_edge if f.delta_d_px is not None]
    assert max(edge_errs) < 0.06, f"Edge contamination leaked into interior estimate: errs={edge_errs}"

    # Part B: 3D foreground occluder via virtual_rig (VGA & 720p)
    occ_max_err = 0.0
    occ_trusted = 0
    occ_rejected = 0
    for idx, spec in enumerate((VGA_SPEC, HD_SPEC)):
        vr_obs, vr_truth = vr_scene(
            seed=720 + idx,
            width=spec["width"],
            height=spec["height"],
            baseline_mm=spec["baseline_mm"],
            fx=spec["fx"],
            fy=spec["fy"],
            d_cx=spec["d_cx"],
            distance_mm=920.0,
            yaw_deg=34.0,
            material="print",
            occlusion=True,
            q6_noise=False,
        )
        obs_occ = observe(vr_truth["corners"], vr_obs["cam"], vr_obs["eyes"])
        for f in obs_occ:
            if not f.visible:
                continue
            if f.trusted:
                occ_trusted += 1
                assert f.delta_d_px is not None
                occ_max_err = max(occ_max_err, abs(f.delta_d_px))
            else:
                occ_rejected += 1

    assert occ_trusted >= 2, "Expected unoccluded faces to remain trusted"
    assert occ_max_err < 0.08, f"Occluded scene trusted face error too high: {occ_max_err:.4f}"
    return {
        "edge_corrupt_trusted": len(trusted_edge),
        "edge_corrupt_max_err_px": round(max(edge_errs), 4),
        "occ_trusted": occ_trusted,
        "occ_rejected": occ_rejected,
        "occ_max_err_px": round(occ_max_err, 4),
    }


def test_large_deviation_rejection() -> dict[str, Any]:
    """Inject large disparity deviations (+/-4.5 px, +9.0 px) -> 0 false acceptances."""
    false_accepts = 0
    total_visible = 0
    reasons: dict[str, int] = {}
    for idx, (spec, inj) in enumerate(
        [
            (VGA_SPEC, +4.5),
            (VGA_SPEC, -4.5),
            (VGA_SPEC, +9.0),
            (HD_SPEC, +4.5),
            (HD_SPEC, -8.5),
        ]
    ):
        corners, cam, eyes, _ = _render_custom_box_scene(
            seed=810 + idx,
            cam_spec=spec,
            yaw_deg=34.0,
            inject_disp_px=inj,
        )
        obs = observe(corners, cam, eyes)
        for f in obs:
            if f.visible:
                total_visible += 1
                reasons[f.reason] = reasons.get(f.reason, 0) + 1
                if f.trusted:
                    false_accepts += 1

    assert false_accepts == 0, f"Large deviation false acceptances={false_accepts}/{total_visible}, reasons={reasons}"
    return {"total_visible": total_visible, "false_accepts": false_accepts, "reasons": reasons}


def test_patch_level_inplane_gradient() -> dict[str, Any]:
    """Verify optional patch-level observations recover in-plane disparity residual gradient from yaw error."""
    corners_true, cam, eyes, meta = _render_custom_box_scene(
        seed=901,
        cam_spec=HD_SPEC,
        distance_mm=900.0,
        yaw_deg=36.0,
        pitch_deg=32.0,
    )
    # Perturb estimated cuboid yaw around its vertical axis by +2.5 degrees (keeping center fixed)
    target = meta["target"]
    e_h = target.axes[0]
    rad = math.radians(2.5)
    c_r, s_r = math.cos(rad), math.sin(rad)
    rel = corners_true - target.center[None, :]
    # Rodrigues around e_h
    dot = (rel @ e_h)[:, None] * e_h[None, :]
    cross = np.cross(e_h[None, :], rel)
    corners_yawed = target.center[None, :] + dot + (rel - dot) * c_r + cross * s_r

    obs = observe(corners_yawed, cam, eyes, return_patches=True)
    checked = 0
    grad_errs: list[float] = []
    disp_true = meta["rendered"].disp_true_px

    for f in obs:
        if not f.trusted or f.plane_residual_grad_st is None:
            continue
        assert len(f.patches) == f.n_valid_patches
        inliers = [p for p in f.patches if p.inlier]
        assert len(inliers) == f.n_inlier_patches
        # Ground truth residual at each inlier patch center from exact rendered disparity
        st = np.array([[p.s, p.t] for p in inliers], dtype=np.float64)
        gt_delta = np.array(
            [float(disp_true[int(round(p.v)), int(round(p.u))]) - p.d_model_px for p in inliers],
            dtype=np.float64,
        )
        if not np.all(np.isfinite(gt_delta)):
            continue
        A = np.column_stack([np.ones(len(inliers)), st[:, 0], st[:, 1]])
        sol_gt, *_ = np.linalg.lstsq(A, gt_delta, rcond=None)
        est_g = np.array(f.plane_residual_grad_st, dtype=np.float64)
        gt_g = sol_gt[1:3]
        err_g = float(np.linalg.norm(est_g - gt_g))
        grad_errs.append(err_g)
        checked += 1

    assert checked >= 2, f"Expected >=2 faces with in-plane gradient fit, got {checked}"
    assert max(grad_errs) < 0.25, f"In-plane gradient recovery error too large: {grad_errs}"
    return {"faces_checked": checked, "max_grad_err_px_per_span": round(max(grad_errs), 4)}


def benchmark_runtime_and_memory() -> dict[str, Any]:
    """Measure single-thread CPU latency for VGA and 720p and verify peak RSS < 260 MiB."""
    timings: dict[str, float] = {}
    for label, spec in (("VGA_613", VGA_SPEC), ("720p_1060", HD_SPEC)):
        corners, cam, eyes, _ = _render_custom_box_scene(seed=950, cam_spec=spec, yaw_deg=35.0)
        # Warm-up
        observe(corners, cam, eyes)
        runs = 10
        t0 = time.perf_counter()
        for _ in range(runs):
            observe(corners, cam, eyes)
        dt_ms = (time.perf_counter() - t0) * 1000.0 / runs
        timings[label] = round(dt_ms, 2)

    peak_mib = _peak_rss_mib()
    avail_gib = _avail_phys_gib()
    assert peak_mib < MAX_PEAK_RSS_MIB, f"Peak RSS {peak_mib:.1f} MiB exceeded {MAX_PEAK_RSS_MIB} MiB limit!"
    return {
        "latency_ms": timings,
        "peak_rss_mib": round(peak_mib, 1),
        "avail_phys_gib": round(avail_gib, 3),
    }


def run_all() -> None:
    _set_low_priority()
    _check_memory_guard()
    print(f"[guard] avail_phys={_avail_phys_gib():.3f} GiB (>= {MIN_AVAIL_RAM_GIB} GiB), single-thread CPU")

    tests = [
        ("contract_and_no_wh", test_contract_and_no_width_height),
        ("zero_bias_and_pm025", test_zero_bias_and_pm025_injection),
        ("3d_corner_drift", test_3d_corner_drift_recovery),
        ("exposure_and_slant", test_exposure_and_slant),
        ("constant_low_texture", test_constant_and_low_texture_rejection),
        ("repetitive_patterns", test_repetitive_pattern_rejection),
        ("edge_contam_occlusion", test_edge_contamination_and_occlusion),
        ("large_deviation", test_large_deviation_rejection),
        ("patch_inplane_grad", test_patch_level_inplane_gradient),
        ("runtime_and_memory", benchmark_runtime_and_memory),
    ]

    for name, fn in tests:
        _check_memory_guard()
        t0 = time.perf_counter()
        out = fn()
        dt = time.perf_counter() - t0
        print(f"[PASS] {name} ({dt:.2f}s): {out}")

    print(f"[DONE] All {len(tests)} suites passed. Peak RSS = {_peak_rss_mib():.1f} MiB (< {MAX_PEAK_RSS_MIB} MiB).")


if __name__ == "__main__":
    run_all()
