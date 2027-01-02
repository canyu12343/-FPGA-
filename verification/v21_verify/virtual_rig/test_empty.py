"""Focused self-test for virtual_rig.empty.empty_pair.

Run from repository root D:\\FPGA:
    python -B -X utf8 verification/v21_verify/virtual_rig/test_empty.py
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
import inspect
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

from virtual_rig import scene
from virtual_rig.empty import empty_pair
from virtual_rig.geometry import support_frame

B_SHORT = 30.185
SPECS = (
    (640, 480, 613.25),
    (1280, 720, 1060.0),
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


def _optics_kwargs(
    *,
    width: int,
    focal: float,
    distance_mm: float = 1000.0,
    yaw_deg: float = 34.0,
    dims_mm: tuple[float, float, float] = (270.0, 138.0, 180.0),
    material: str = "print",
    pitch_deg: float = 23.0,
    aim_offset_deg: tuple[float, float] = (0.0, 0.0),
    occlusion: bool = False,
) -> dict:
    """Exact named parameter set passed by pg200/camera.py::optics."""
    return dict(
        width=width,
        distance_mm=distance_mm,
        yaw_deg=yaw_deg,
        dims_mm=dims_mm,
        material=material,
        pitch_deg=pitch_deg,
        aim_offset_deg=aim_offset_deg,
        occlusion=occlusion,
        baseline_mm=B_SHORT,
        fx=focal,
        fy=focal,
        d_cx=0.0,
        q6_noise=False,
        sensor_noise_std=0.0,
        plane_angle_noise_deg=0.0,
        plane_h_noise_mm=0.0,
        aa_samples=2,
    )


def _ncc(a: np.ndarray, b: np.ndarray) -> float:
    a0 = a.astype(np.float64) - float(a.mean())
    b0 = b.astype(np.float64) - float(b.mean())
    denom = math.sqrt(float(np.dot(a0, a0)) * float(np.dot(b0, b0)))
    return float(np.dot(a0, b0) / denom) if denom > 1e-9 else 0.0


def test_signature_contract_and_reproducibility() -> None:
    # Exact parameter name parity with virtual_rig.scene
    sig_scene = inspect.signature(scene)
    sig_empty = inspect.signature(empty_pair)
    assert list(sig_empty.parameters.keys()) == list(sig_scene.parameters.keys()), (
        "empty_pair parameter names must match virtual_rig.scene"
    )

    for w, h, f in SPECS:
        kw = _optics_kwargs(width=w, focal=f)
        pair1 = empty_pair(21, **kw)
        pair2 = empty_pair(21, **kw)
        assert isinstance(pair1, tuple) and len(pair1) == 2
        for img in pair1:
            assert isinstance(img, np.ndarray)
            assert img.shape == (h, w)
            assert img.dtype == np.uint8
            assert img.flags.c_contiguous

        # Exact bit-for-bit reproducibility for fixed seed
        assert np.array_equal(pair1[0], pair2[0])
        assert np.array_equal(pair1[1], pair2[1])

        # Target-only parameters must have zero effect on empty floor (no box leakage)
        kw_alt = _optics_kwargs(
            width=w,
            focal=f,
            yaw_deg=-47.0,
            dims_mm=(340.0, 95.0, 180.0),  # same H=180 -> same fixed camera height
            material="white",
            occlusion=True,
        )
        pair_alt = empty_pair(21, **kw_alt)
        assert np.array_equal(pair1[0], pair_alt[0]), "Empty pair must be invariant to yaw/L/W/material/occlusion"
        assert np.array_equal(pair1[1], pair_alt[1])

    # Different seeds produce distinct empty floors
    kw640 = _optics_kwargs(width=640, focal=613.25)
    p_a = empty_pair(21, **kw640)
    p_b = empty_pair(41, **kw640)
    assert not np.array_equal(p_a[0], p_b[0])


def test_outer_unoccluded_stability_both_specs() -> None:
    # Include both normal pitch (23 deg) and low pitch with above-horizon sky (14 deg) + occlusion
    configs = [
        (21, 640, 480, 613.25, 1000.0, (270.0, 138.0, 180.0), 34.0, 23.0, "print", False),
        (162, 640, 480, 613.25, 1000.0, (310.0, 170.0, 188.0), 45.0, 18.0, "print", True),
        (72, 1280, 720, 1060.0, 2000.0, (370.0, 200.0, 240.0), 28.0, 14.0, "print", False),
        (21, 1280, 720, 1060.0, 1000.0, (270.0, 138.0, 180.0), 34.0, 23.0, "white", False),
    ]
    for seed, w, h, f, dist, dims, yaw, pitch, mat, occ in configs:
        kw = _optics_kwargs(
            width=w,
            focal=f,
            distance_mm=dist,
            yaw_deg=yaw,
            dims_mm=dims,
            material=mat,
            pitch_deg=pitch,
            occlusion=occ,
        )
        obs, truth = scene(seed, **kw)
        el, er = empty_pair(seed, **kw)
        sl, sr = obs["eyes"]

        # Define outer ring completely away from target box, occluder, cast shadow, and AO halo:
        # Take left/right/top/bottom outer border band excluding any pixel within 16 px of foreground
        # AND excluding the shadow-affected floor band (where scene < empty - 2).
        m = truth["masks"]
        k_dil = 33 if w == 640 else 65
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_dil, k_dil))
        for eye_name, e_im, s_im, fid in (
            ("L", el, sl, m["face_id_left"]),
            ("R", er, sr, m["face_id_right"]),
        ):
            fg = (fid >= 1)
            fg_halo = cv2.dilate(fg.astype(np.uint8), kernel).astype(bool)
            # Outer perimeter strip (outer 12% of frame on all 4 sides) outside fg_halo
            mx, my = int(round(w * 0.12)), int(round(h * 0.12))
            outer_band = np.zeros((h, w), dtype=bool)
            outer_band[:my, :] = True
            outer_band[-my:, :] = True
            outer_band[:, :mx] = True
            outer_band[:, -mx:] = True
            outer_clean = outer_band & (~fg_halo)
            # Exclude any long cast shadow reaching into the outer border
            # (check independently on floor pixels that are NOT darker in scene than empty)
            lit_outer = outer_clean & (s_im.astype(np.int16) >= e_im.astype(np.int16) - 2)
            # Ensure most of the outer perimeter is untouched (shadow only affects one quadrant)
            assert lit_outer.sum() > 0.60 * outer_clean.sum(), (
                f"Too much outer perimeter differed for seed={seed} {w}x{h} {eye_name}"
            )
            diff = np.abs(e_im[lit_outer].astype(np.float64) - s_im[lit_outer].astype(np.float64))
            mae = float(diff.mean())
            p99 = float(np.percentile(diff, 99))
            exact_frac = float((diff <= 1.0).mean())
            corr = _ncc(e_im[lit_outer], s_im[lit_outer])
            assert mae < 0.25, f"seed={seed} {w}x{h} {eye_name}: outer MAE={mae:.3f}"
            assert p99 <= 1.0, f"seed={seed} {w}x{h} {eye_name}: outer p99={p99:.2f}"
            assert exact_frac > 0.99, f"seed={seed} {w}x{h} {eye_name}: exact(<=1)={exact_frac:.4f}"
            assert corr > 0.9995, f"seed={seed} {w}x{h} {eye_name}: outer NCC={corr:.6f}"


def test_shadow_box_and_occluder_removal() -> None:
    cases_check = [
        (21, 640, 613.25, 1000.0, (270.0, 138.0, 180.0), 34.0, 23.0, "print", False),
        (30, 640, 613.25, 500.0, (174.0, 72.0, 105.0), -32.0, 28.0, "white", False),
        (162, 640, 613.25, 1000.0, (310.0, 170.0, 188.0), 45.0, 18.0, "print", True),
        (21, 1280, 1060.0, 1000.0, (270.0, 138.0, 180.0), 34.0, 23.0, "print", False),
        (162, 1280, 1060.0, 1000.0, (310.0, 170.0, 188.0), 45.0, 18.0, "print", True),
    ]
    for seed, w, f, dist, dims, yaw, pitch, mat, occ in cases_check:
        kw = _optics_kwargs(
            width=w,
            focal=f,
            distance_mm=dist,
            yaw_deg=yaw,
            dims_mm=dims,
            material=mat,
            pitch_deg=pitch,
            occlusion=occ,
        )
        obs, truth = scene(seed, **kw)
        el, er = empty_pair(seed, **kw)
        sl, sr = obs["eyes"]
        m = truth["masks"]

        # 1. Box removal: inside box mask, empty pair must clearly differ from scene
        #    and match lit floor brightness distribution rather than box appearance
        vis_l = m["visible_mask_left"]
        vis_r = m["visible_mask_right"]
        box_mae_l = float(np.mean(np.abs(el[vis_l].astype(np.float64) - sl[vis_l].astype(np.float64))))
        box_mae_r = float(np.mean(np.abs(er[vis_r].astype(np.float64) - sr[vis_r].astype(np.float64))))
        assert box_mae_l > 15.0 and box_mae_r > 15.0, (
            f"seed={seed} {w}: box appears not removed (mae L={box_mae_l:.1f}, R={box_mae_r:.1f})"
        )

        # 2. Occluder removal when occlusion=True
        if occ:
            occ_l = m["occluder_mask_left"]
            assert int(occ_l.sum()) > 400
            occ_mae = float(np.mean(np.abs(el[occ_l].astype(np.float64) - sl[occ_l].astype(np.float64))))
            assert occ_mae > 18.0, f"seed={seed} {w}: occluder not removed (mae={occ_mae:.1f})"

        # 3. Cast shadow removal on floor:
        #    Identify cast-shadow pixels on the floor in `scene` (floor in scene, darkened by >= 12 gray levels)
        floor_l = m["face_id_left"] == 0
        # Erode floor away from foreground boundary so PSF edge blending is excluded
        floor_clean = cv2.erode(
            floor_l.astype(np.uint8),
            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)),
        ).astype(bool)
        delta = el.astype(np.float64) - sl.astype(np.float64)
        shadow_px = floor_clean & (delta >= 12.0)
        lit_floor_px = floor_clean & (np.abs(delta) <= 1.0)
        assert int(shadow_px.sum()) > (300 if w == 640 else 1000), (
            f"seed={seed} {w}: expected visible floor shadow in scene, got {int(shadow_px.sum())} px"
        )
        assert int(lit_floor_px.sum()) > 2000

        # Compare shadow pixels against the immediately surrounding lit floor ring
        # (same overhead lamp falloff distance, avoiding far-floor luminance bias)
        ring_k = 31 if w == 640 else 61
        shd_ring = (
            cv2.dilate(shadow_px.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (ring_k, ring_k))).astype(bool)
            & lit_floor_px
        )
        assert int(shd_ring.sum()) > 100

        # In `scene`, shadow_px is dramatically darker than its surrounding lit ring;
        # in `empty_pair`, shadow_px recovers continuous lit-floor luminance!
        scene_ring_mean = float(sl[shd_ring].mean())
        scene_shd_mean = float(sl[shadow_px].mean())
        empty_ring_mean = float(el[shd_ring].mean())
        empty_shd_mean = float(el[shadow_px].mean())

        assert scene_ring_mean - scene_shd_mean > 25.0, (
            f"Scene must actually have a dark cast shadow (ring={scene_ring_mean:.1f}, shd={scene_shd_mean:.1f})"
        )
        assert abs(empty_shd_mean - empty_ring_mean) < 0.12 * empty_ring_mean, (
            f"seed={seed} {w}: residual shadow in empty_pair? "
            f"empty_shd={empty_shd_mean:.1f} vs empty_ring={empty_ring_mean:.1f} "
            f"(scene_shd={scene_shd_mean:.1f})"
        )
        # Also verify right eye recovers shadow region
        floor_r = m["face_id_right"] == 0
        floor_r_clean = cv2.erode(
            floor_r.astype(np.uint8),
            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)),
        ).astype(bool)
        shadow_r = floor_r_clean & ((er.astype(np.float64) - sr.astype(np.float64)) >= 12.0)
        assert int(shadow_r.sum()) > (300 if w == 640 else 1000)


def test_empty_floor_stereo_epipolar_consistency() -> None:
    """Verify the empty pair itself is a physically consistent 3D stereo floor."""
    for w, h, f in SPECS:
        kw = _optics_kwargs(width=w, focal=f, distance_mm=1000.0, pitch_deg=23.0)
        el, er = empty_pair(21, **kw)
        # Analytical floor depth & disparity for this exact camera
        _, _, n_true = support_frame(pitch_deg=23.0, roll_deg=0.0)
        cx, cy = w * 0.5, h * 0.5
        rig_mid = np.array([0.5 * B_SHORT, 0.0, 0.0], dtype=np.float64)
        floor_origin = rig_mid + np.array([0.0, 0.0, 1000.0]) - 0.5 * 180.0 * n_true
        h_true = float(-np.dot(n_true, floor_origin))

        xn = (np.arange(w, dtype=np.float64) - cx) / f
        yn = (np.arange(h, dtype=np.float64) - cy) / f
        denom = n_true[0] * xn[None, :] + n_true[1] * yn[:, None] + n_true[2]
        ok = denom < -0.05  # strictly below horizon, avoiding extreme grazing distance
        z_floor = np.where(ok, -h_true / np.where(ok, denom, -1.0), np.nan)
        ok &= np.isfinite(z_floor) & (z_floor < 6000.0)
        disp = np.where(ok, f * B_SHORT / np.where(ok, z_floor, 1.0), 0.0)

        xs = np.arange(w, dtype=np.float32)[None, :] - disp.astype(np.float32)
        ys = np.broadcast_to(np.arange(h, dtype=np.float32)[:, None], (h, w)).copy()
        valid = ok & (xs >= 2.0) & (xs <= float(w - 3))
        er_warp = cv2.remap(er, xs, ys, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).astype(np.float64)
        mae = float(np.mean(np.abs(el[valid].astype(np.float64) - er_warp[valid])))
        corr = _ncc(el[valid], er_warp[valid])
        assert mae < 1.8, f"Empty floor stereo MAE too high at {w}x{h}: {mae:.3f}"
        assert corr > 0.992, f"Empty floor stereo NCC too low at {w}x{h}: {corr:.5f}"


def main() -> int:
    _set_low_priority()
    tracemalloc.start()
    t0 = time.perf_counter()

    tests = [
        test_signature_contract_and_reproducibility,
        test_outer_unoccluded_stability_both_specs,
        test_shadow_box_and_occluder_removal,
        test_empty_floor_stereo_epipolar_consistency,
    ]
    for fn in tests:
        ts = time.perf_counter()
        fn()
        gc.collect()
        dt = time.perf_counter() - ts
        print(f"[PASS] {fn.__name__:<46s} {dt:6.2f} s")

    total_s = time.perf_counter() - t0
    _, py_peak_bytes = tracemalloc.get_traced_memory()
    tracemalloc.stop()
    py_peak_mib = py_peak_bytes / (1024.0 * 1024.0)
    rss_peak_mib = _peak_rss_mib()

    print("-" * 64)
    print(f"All {len(tests)} empty_pair tests passed in {total_s:.2f} s")
    print(f"Python tracemalloc peak: {py_peak_mib:.1f} MiB")
    if rss_peak_mib is not None:
        print(f"Process PeakWorkingSetSize: {rss_peak_mib:.1f} MiB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
