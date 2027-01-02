"""Standalone single-core self-test for verification/v21_verify/virtual_sheet.

Run from repository root D:\\FPGA:
    python -B -X utf8 verification/v21_verify/virtual_sheet/test_sheet.py
"""

from __future__ import annotations

import os

# Enforce single-threaded math libraries before importing numpy / cv2
for _var in (
    "OMP_NUM_THREADS",
    "OPENBLAS_NUM_THREADS",
    "MKL_NUM_THREADS",
    "NUMEXPR_NUM_THREADS",
    "OPENCV_FOR_THREADS_NUM",
    "VECLIB_MAXIMUM_THREADS",
    "BLIS_NUM_THREADS",
):
    os.environ[_var] = "1"

import ctypes
import gc
import math
import sys
import time
import tracemalloc
from pathlib import Path

V21_DIR = Path(__file__).resolve().parents[1]
if str(V21_DIR) not in sys.path:
    sys.path.insert(0, str(V21_DIR))

import cv2
import numpy as np

cv2.setNumThreads(1)
cv2.ocl.setUseOpenCL(False)

import virtual_sheet

B_SHORT = 30.185
PITCH_DEG = 22.0
HEIGHT_MM = 400.0
FORWARD_MM = 900.0

STANDARD_CAMS = (
    dict(
        fx=613.25,
        fy=613.25,
        cx=320.0,
        cy=240.0,
        d_cx=0.0,
        baseline_mm=B_SHORT,
        width=640,
        height=480,
    ),
    dict(
        fx=1060.0,
        fy=1060.0,
        cx=640.0,
        cy=360.0,
        d_cx=0.0,
        baseline_mm=B_SHORT,
        width=1280,
        height=720,
    ),
)


def _set_low_priority() -> None:
    if os.name == "nt":
        try:
            BELOW_NORMAL_PRIORITY_CLASS = 0x00004000
            k32 = ctypes.windll.kernel32
            k32.GetCurrentProcess.restype = ctypes.c_void_p
            k32.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
            k32.SetPriorityClass(k32.GetCurrentProcess(), BELOW_NORMAL_PRIORITY_CLASS)
        except Exception:
            pass


def _peak_rss_mib() -> float | None:
    if os.name != "nt":
        return None
    try:
        class PROCESS_MEMORY_COUNTERS(ctypes.Structure):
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

        counters = PROCESS_MEMORY_COUNTERS()
        counters.cb = ctypes.sizeof(PROCESS_MEMORY_COUNTERS)
        k32 = ctypes.windll.kernel32
        k32.GetCurrentProcess.restype = ctypes.c_void_p
        psapi = ctypes.windll.psapi
        psapi.GetProcessMemoryInfo.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_ulong]
        psapi.GetProcessMemoryInfo.restype = ctypes.c_int
        ok = psapi.GetProcessMemoryInfo(k32.GetCurrentProcess(), ctypes.byref(counters), counters.cb)
        if ok:
            return counters.PeakWorkingSetSize / (1024.0 * 1024.0)
    except Exception:
        pass
    return None


def _plane_normal(pitch_deg: float, roll_deg: float = 0.0) -> np.ndarray:
    p = math.radians(pitch_deg)
    r = math.radians(roll_deg)
    n = np.array([0.0, -math.cos(p), -math.sin(p)], dtype=np.float64)
    if abs(r) > 1e-12:
        c, s = math.cos(-r), math.sin(-r)
        rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        n = rz @ n
    return n / float(np.linalg.norm(n))


def _detect_sb(img_u8: np.ndarray) -> tuple[bool, np.ndarray | None]:
    """Direct full-frame cv2.findChessboardCornersSB (no cropping, no truth used)."""
    # On HD 1280x720, CALIB_CB_ACCURACY upsamples 2x to 2560x1440 (>190 MiB), so use flags=0 on HD
    flags = cv2.CALIB_CB_ACCURACY if img_u8.shape[1] <= 800 else 0
    ok, pts = cv2.findChessboardCornersSB(img_u8, (9, 6), flags=flags)
    if not ok or pts is None or len(pts) != 54:
        return False, None
    return True, pts.reshape(54, 2).astype(np.float64)


def _corner_error_stats(det: np.ndarray, uv_true: np.ndarray) -> tuple[float, float, bool]:
    """Compare detected (54,2) corners against truth allowing 180-deg board reversal."""
    err_fwd = np.linalg.norm(det - uv_true, axis=1)
    err_rev = np.linalg.norm(det[::-1] - uv_true, axis=1)
    rmse_fwd = float(np.sqrt(np.mean(err_fwd ** 2)))
    rmse_rev = float(np.sqrt(np.mean(err_rev ** 2)))
    if rmse_fwd <= rmse_rev:
        return rmse_fwd, float(np.max(err_fwd)), False
    return rmse_rev, float(np.max(err_rev)), True


def test_contract_geometry_and_determinism() -> None:
    n = _plane_normal(PITCH_DEG)
    cam = STANDARD_CAMS[0]
    (l1, r1), tr1 = virtual_sheet.render(cam, n, HEIGHT_MM, forward_mm=FORWARD_MM, seed=7, noise=1.25)
    (l2, r2), tr2 = virtual_sheet.render(cam, n, HEIGHT_MM, forward_mm=FORWARD_MM, seed=7, noise=1.25)

    # Return types & C-contiguous uint8 eyes
    for img in (l1, r1):
        assert isinstance(img, np.ndarray)
        assert img.shape == (480, 640) and img.dtype == np.uint8 and img.flags.c_contiguous
    assert np.array_equal(l1, l2) and np.array_equal(r1, r2)
    assert np.array_equal(tr1["corners_xyz"], tr2["corners_xyz"])

    # Truth geometry: 54 corners strictly on n·X + h = 0, exact 24 mm grid, farthest-left first
    c = tr1["corners_xyz"]
    assert c.shape == (54, 3) and c.dtype == np.float64
    assert tr1["uv_left"].shape == (54, 2) and tr1["uv_right"].shape == (54, 2)
    assert isinstance(tr1["clipped"], bool) and not tr1["clipped"]

    signed = c @ n + HEIGHT_MM
    assert float(np.max(np.abs(signed))) < 1e-10, f"Corners deviate from plane: {np.max(np.abs(signed))}"

    grid = c.reshape(6, 9, 3)
    col_steps = np.linalg.norm(np.diff(grid, axis=1), axis=2)
    row_steps = np.linalg.norm(np.diff(grid, axis=0), axis=2)
    assert np.allclose(col_steps, 24.0, atol=1e-10)
    assert np.allclose(row_steps, 24.0, atol=1e-10)
    # Row 0 is farthest (largest Z), row 5 is nearest (smallest Z); col 0 is leftmost (smallest X)
    assert float(grid[0, :, 2].mean()) > float(grid[5, :, 2].mean()) + 90.0
    assert float(grid[:, 0, 0].mean()) < float(grid[:, 8, 0].mean()) - 180.0
    # Stereo epipolar relation on truth projections
    uv_l, uv_r = tr1["uv_left"], tr1["uv_right"]
    assert np.allclose(uv_l[:, 1], uv_r[:, 1], atol=1e-12)
    expected_d = cam["fx"] * cam["baseline_mm"] / c[:, 2] + cam["d_cx"]
    assert np.allclose(uv_l[:, 0] - uv_r[:, 0], expected_d, atol=1e-10)

    # Positive yaw rotates right end (+Xs) deeper (larger Z)
    _, tr_yaw = virtual_sheet.render(cam, n, HEIGHT_MM, forward_mm=FORWARD_MM, yaw_deg=30.0, seed=7, noise=0.0)
    g_yaw = tr_yaw["corners_xyz"].reshape(6, 9, 3)
    assert float(g_yaw[0, 8, 2]) > float(g_yaw[0, 0, 2]) + 75.0, "Positive yaw must turn right end deeper"

    # Left and right noise realizations must be independent (check against noiseless render)
    (l0, r0), _ = virtual_sheet.render(cam, n, HEIGHT_MM, forward_mm=FORWARD_MM, seed=7, noise=0.0)
    nl = l1.astype(np.float64) - l0.astype(np.float64)
    nr = r1.astype(np.float64) - r0.astype(np.float64)
    corr = float(np.corrcoef(nl.ravel(), nr.ravel())[0, 1])
    assert abs(corr) < 0.05, f"Left/right sensor noise appears correlated: r={corr:.4f}"


def test_standard_detection_and_accuracy() -> None:
    n = _plane_normal(PITCH_DEG)
    for cam in STANDARD_CAMS:
        w, h, f = cam["width"], cam["height"], cam["fx"]
        for noise_val, max_rmse in ((0.0, 0.12), (1.25, 0.22)):
            (l_im, r_im), truth = virtual_sheet.render(
                cam,
                n,
                HEIGHT_MM,
                forward_mm=FORWARD_MM,
                lateral_mm=0.0,
                yaw_deg=0.0,
                pitch_mm=24.0,
                seed=11,
                noise=noise_val,
            )
            assert not truth["clipped"], f"Standard case unexpectedly clipped at {w}x{h}"
            ok_l, det_l = _detect_sb(l_im)
            ok_r, det_r = _detect_sb(r_im)
            assert ok_l and det_l is not None, f"Left SB detection failed at {w}x{h}, noise={noise_val}"
            assert ok_r and det_r is not None, f"Right SB detection failed at {w}x{h}, noise={noise_val}"

            rmse_l, mx_l, _ = _corner_error_stats(det_l, truth["uv_left"])
            rmse_r, mx_r, _ = _corner_error_stats(det_r, truth["uv_right"])
            print(
                f"  [std {w:4d}x{h:3d} f={f:6.2f} noise={noise_val:4.2f}] "
                f"L rmse={rmse_l:.4f} max={mx_l:.4f} px | R rmse={rmse_r:.4f} max={mx_r:.4f} px"
            )
            assert rmse_l < max_rmse and rmse_r < max_rmse
            assert mx_l < max_rmse * 3.0 and mx_r < max_rmse * 3.0


def test_tilt_yaw_and_lateral_shifts() -> None:
    # Yaw rotations, lateral shifts, and rolled ground normal (without touching camera intrinsics)
    scenarios = [
        ("yaw+28", STANDARD_CAMS[0], _plane_normal(PITCH_DEG), 900.0, 0.0, 28.0),
        ("yaw-28", STANDARD_CAMS[0], _plane_normal(PITCH_DEG), 900.0, 0.0, -28.0),
        ("lat+150", STANDARD_CAMS[0], _plane_normal(PITCH_DEG), 920.0, 150.0, 12.0),
        ("lat-150", STANDARD_CAMS[0], _plane_normal(PITCH_DEG), 920.0, -150.0, -12.0),
        ("roll+6", STANDARD_CAMS[0], _plane_normal(PITCH_DEG, roll_deg=6.0), 900.0, 40.0, 18.0),
        ("hd_yaw+30_lat-120", STANDARD_CAMS[1], _plane_normal(PITCH_DEG), 920.0, -120.0, 30.0),
        ("hd_yaw-25_lat+140", STANDARD_CAMS[1], _plane_normal(PITCH_DEG), 920.0, 140.0, -25.0),
    ]
    for idx, (tag, cam, n, fwd, lat, yaw) in enumerate(scenarios):
        (l_im, r_im), truth = virtual_sheet.render(
            cam,
            n,
            HEIGHT_MM,
            forward_mm=fwd,
            lateral_mm=lat,
            yaw_deg=yaw,
            pitch_mm=24.0,
            seed=20 + idx,
            noise=1.25,
        )
        assert not truth["clipped"], f"{tag}: unexpectedly clipped"
        ok_l, det_l = _detect_sb(l_im)
        ok_r, det_r = _detect_sb(r_im)
        assert ok_l and det_l is not None, f"{tag}: Left SB detection failed"
        assert ok_r and det_r is not None, f"{tag}: Right SB detection failed"
        rmse_l, mx_l, rev_l = _corner_error_stats(det_l, truth["uv_left"])
        rmse_r, mx_r, rev_r = _corner_error_stats(det_r, truth["uv_right"])
        # Also verify true subpixel saddle geometry via small-window cornerSubPix from SB detections
        crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4)
        ref_l = cv2.cornerSubPix(l_im, det_l.astype(np.float32).reshape(-1, 1, 2).copy(), (3, 3), (-1, -1), crit).reshape(54, 2)
        ref_r = cv2.cornerSubPix(r_im, det_r.astype(np.float32).reshape(-1, 1, 2).copy(), (3, 3), (-1, -1), crit).reshape(54, 2)
        s_rmse_l, _, _ = _corner_error_stats(ref_l.astype(np.float64), truth["uv_left"])
        s_rmse_r, _, _ = _corner_error_stats(ref_r.astype(np.float64), truth["uv_right"])
        print(
            f"  [{tag:18s}] SB L={rmse_l:.4f}(max {mx_l:.3f}) R={rmse_r:.4f}(max {mx_r:.3f}) | "
            f"subPix L={s_rmse_l:.4f} R={s_rmse_r:.4f} px"
        )
        sb_lim = 0.85
        mx_lim = 2.00 if cam["width"] == 640 else 1.20
        assert rmse_l < sb_lim and rmse_r < sb_lim
        assert mx_l < mx_lim and mx_r < mx_lim
        assert s_rmse_l < 0.10 and s_rmse_r < 0.10


def test_out_of_bounds_clipping_honest() -> None:
    n = _plane_normal(PITCH_DEG)
    oob_cases = [
        ("vga_right_oob", STANDARD_CAMS[0], 900.0, 520.0, 0.0),
        ("vga_left_oob", STANDARD_CAMS[0], 900.0, -520.0, 0.0),
        ("vga_near_oob", STANDARD_CAMS[0], 320.0, 0.0, 0.0),
        ("hd_right_oob", STANDARD_CAMS[1], 900.0, 560.0, 15.0),
        ("behind_camera", STANDARD_CAMS[0], -400.0, 0.0, 0.0),
    ]
    for idx, (tag, cam, fwd, lat, yaw) in enumerate(oob_cases):
        (l_im, r_im), truth = virtual_sheet.render(
            cam,
            n,
            HEIGHT_MM,
            forward_mm=fwd,
            lateral_mm=lat,
            yaw_deg=yaw,
            pitch_mm=24.0,
            seed=40 + idx,
            noise=1.25,
        )
        assert l_im.shape == (cam["height"], cam["width"]) and l_im.dtype == np.uint8
        assert r_im.shape == (cam["height"], cam["width"]) and r_im.dtype == np.uint8
        assert truth["clipped"] is True, f"{tag}: expected clipped=True"
        assert truth["corners_clipped"] is True, f"{tag}: expected inner corners clipped"
        # Verify honesty: at least one corner truly lies outside image bounds (or behind camera)
        uv_l, uv_r = truth["uv_left"], truth["uv_right"]
        w, h = float(cam["width"]), float(cam["height"])
        any_out = (
            np.any(~np.isfinite(uv_l))
            or np.any(~np.isfinite(uv_r))
            or np.any(uv_l[:, 0] < 0.0)
            or np.any(uv_l[:, 0] >= w)
            or np.any(uv_l[:, 1] < 0.0)
            or np.any(uv_l[:, 1] >= h)
            or np.any(uv_r[:, 0] < 0.0)
            or np.any(uv_r[:, 0] >= w)
            or np.any(uv_r[:, 1] < 0.0)
            or np.any(uv_r[:, 1] >= h)
        )
        assert any_out, f"{tag}: clipped reported True without out-of-bounds corner"
        # Full 9x6 board cannot be detected when inner corners are clipped
        ok_l, _ = _detect_sb(l_im)
        ok_r, _ = _detect_sb(r_im)
        assert not (ok_l and ok_r), f"{tag}: expected SB detection to fail on clipped eye"


def main() -> int:
    _set_low_priority()
    tracemalloc.start()
    t0 = time.perf_counter()

    tests = [
        test_contract_geometry_and_determinism,
        test_standard_detection_and_accuracy,
        test_tilt_yaw_and_lateral_shifts,
        test_out_of_bounds_clipping_honest,
    ]
    for fn in tests:
        ts = time.perf_counter()
        fn()
        gc.collect()
        dt = time.perf_counter() - ts
        print(f"[PASS] {fn.__name__:<44s} {dt:6.2f} s")

    total_s = time.perf_counter() - t0
    _, py_peak_bytes = tracemalloc.get_traced_memory()
    tracemalloc.stop()
    py_peak_mib = py_peak_bytes / (1024.0 * 1024.0)
    rss_peak_mib = _peak_rss_mib()

    print("-" * 64)
    print(f"All {len(tests)} virtual_sheet tests passed in {total_s:.2f} s")
    print(f"Python tracemalloc peak: {py_peak_mib:.1f} MiB")
    if rss_peak_mib is not None:
        print(f"Process PeakWorkingSetSize: {rss_peak_mib:.1f} MiB")
        assert rss_peak_mib < 180.0, f"Peak RSS {rss_peak_mib:.1f} MiB exceeded 180 MiB limit!"
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
