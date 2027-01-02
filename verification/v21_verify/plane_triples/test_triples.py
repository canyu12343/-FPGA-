#!/usr/bin/env python3
"""Offline single-threaded unit tests & AB/BA benchmark for V21 plane_triples.

Usage (from repository root D:\\FPGA):
    python -B -X utf8 verification/v21_verify/plane_triples/test_triples.py
"""
from __future__ import annotations

import ctypes
import os
import sys
import time
import unittest
from pathlib import Path

# Enforce single-threaded BLAS/OpenMP before importing NumPy.
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"
os.environ["MKL_NUM_THREADS"] = "1"
os.environ["NUMEXPR_NUM_THREADS"] = "1"

import numpy as np  # noqa: E402

_THIS_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _THIS_DIR.parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from software.host_pc.geometry_v11.v21 import plane_triples  # noqa: E402

MAX_MEM_MIB = 180.0


def ref_candidates(
    rays: np.ndarray,
    d: np.ndarray,
    ids: np.ndarray,
    fb: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Verbatim reference equivalent to optics/support.py:seed() lines 37-42."""
    if len(ids) == 0:
        return np.empty(0, dtype=np.intp), np.empty((0, 3), dtype=np.float64)
    d64 = np.asarray(d, dtype=np.float64)
    keep1 = np.abs(np.linalg.det(rays[ids])) > 0.01
    idx1 = np.flatnonzero(keep1)
    if len(idx1) == 0:
        return np.empty(0, dtype=np.intp), np.empty((0, 3), dtype=np.float64)
    ids1 = ids[idx1]
    norm = np.linalg.solve(rays[ids1], d64[ids1, None])[:, :, 0]
    size = np.linalg.norm(norm, axis=1)
    keep2 = (
        (norm[:, 1] > 0.45 * size)
        & (norm[:, 2] > 0.04 * size)
        & (np.abs(norm[:, 0]) < 0.45 * size)
        & (size > fb / 4500.0)
        & (size < fb / 60.0)
    )
    return (
        np.ascontiguousarray(idx1[keep2], dtype=np.intp),
        np.ascontiguousarray(norm[keep2], dtype=np.float64),
    )


def peak_rss_mib() -> float:
    if sys.platform != "win32":
        return 0.0

    class PROCESS_MEMORY_COUNTERS(ctypes.Structure):
        _fields_ = [
            ("cb", ctypes.c_uint32),
            ("PageFaultCount", ctypes.c_uint32),
            ("PeakWorkingSetSize", ctypes.c_size_t),
            ("WorkingSetSize", ctypes.c_size_t),
            ("QuotaPeakPagedPoolUsage", ctypes.c_size_t),
            ("QuotaPagedPoolUsage", ctypes.c_size_t),
            ("QuotaPeakNonPagedPoolUsage", ctypes.c_size_t),
            ("QuotaNonPagedPoolUsage", ctypes.c_size_t),
            ("PagefileUsage", ctypes.c_size_t),
            ("PeakPagefileUsage", ctypes.c_size_t),
        ]

    pmc = PROCESS_MEMORY_COUNTERS()
    pmc.cb = ctypes.sizeof(pmc)
    kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel32.GetCurrentProcess.restype = ctypes.c_void_p
    psapi = ctypes.WinDLL("psapi", use_last_error=True)
    psapi.GetProcessMemoryInfo.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_uint32]
    psapi.GetProcessMemoryInfo.restype = ctypes.c_int
    handle = kernel32.GetCurrentProcess()
    if psapi.GetProcessMemoryInfo(handle, ctypes.byref(pmc), pmc.cb):
        return pmc.PeakWorkingSetSize / (1024.0 * 1024.0)
    return 0.0


def max_ulp_diff_f32(a: np.ndarray, b: np.ndarray) -> int:
    if a.size == 0:
        return 0
    au = a.view(np.uint32).astype(np.int64)
    bu = b.view(np.uint32).astype(np.int64)
    ao = np.where((au & 0x80000000) != 0, 0x80000000 - au, au)
    bo = np.where((bu & 0x80000000) != 0, 0x80000000 - bu, bu)
    return int(np.max(np.abs(ao - bo)))


def synth_scene(
    rng: np.random.Generator,
    *,
    width: int,
    height: int,
    n_pts: int,
    n_triples: int = 5200,
    fx: float | None = None,
    baseline_mm: float | None = None,
    outlier_frac: float = 0.30,
):
    if fx is None:
        fx = float(rng.uniform(0.75 * width, 1.35 * width))
    fy = fx * float(rng.uniform(0.97, 1.03))
    cx = width * float(rng.uniform(0.45, 0.55))
    cy = height * float(rng.uniform(0.45, 0.55))
    if baseline_mm is None:
        baseline_mm = float(rng.uniform(45.0, 140.0))
    fb = fx * baseline_mm

    u = rng.uniform(0.0, float(width - 1), size=n_pts)
    v = rng.uniform(0.0, float(height - 1), size=n_pts)
    rays = np.column_stack([(u - cx) / fx, (v - cy) / fy, np.ones(n_pts, dtype=np.float64)])

    # Random valid ground plane within typical camera tilt & height ranges
    ny = float(rng.uniform(0.55, 0.96))
    nz = float(rng.uniform(0.08, 0.55))
    nx = float(rng.uniform(-0.30, 0.30))
    n_vec = np.array([nx, ny, nz], dtype=np.float64)
    n_vec /= np.linalg.norm(n_vec)
    cam_h_mm = float(rng.uniform(150.0, 1800.0))
    true_plane = n_vec * (fb / cam_h_mm)

    d = rays @ true_plane + rng.normal(0.0, float(rng.uniform(0.08, 0.45)), size=n_pts)
    if outlier_frac > 0.0:
        mask = rng.random(n_pts) < outlier_frac
        d[mask] = rng.uniform(2.0, 160.0, size=int(mask.sum()))
    d = np.clip(d, 0.5, 250.0)
    ids = rng.integers(n_pts, size=(n_triples, 3), dtype=np.intp)
    return rays, d, ids, fb


class TestPlaneTriples(unittest.TestCase):
    def _assert_matches_ref(self, rays, d, ids, fb, label: str = ""):
        ref_ids, ref_p = ref_candidates(rays, d, ids, fb)
        got_ids, got_p = plane_triples.candidates(rays, d, ids, fb)

        self.assertIsInstance(got_ids, np.ndarray, msg=label)
        self.assertIsInstance(got_p, np.ndarray, msg=label)
        self.assertEqual(got_ids.ndim, 1, msg=label)
        self.assertEqual(got_ids.dtype, np.intp, msg=label)
        self.assertEqual(got_p.ndim, 2, msg=label)
        self.assertEqual(got_p.shape[1], 3, msg=label)
        self.assertEqual(got_p.dtype, np.float64, msg=label)
        self.assertTrue(got_p.flags.c_contiguous, msg=f"{label}: planes not C-contiguous")
        self.assertEqual(len(got_ids), len(got_p), msg=label)

        self.assertTrue(
            np.array_equal(ref_ids, got_ids),
            msg=f"{label}: raw_ids mismatch (ref={len(ref_ids)}, got={len(got_ids)})",
        )
        if len(ref_p):
            ref_f32 = ref_p.astype(np.float32)
            got_f32 = got_p.astype(np.float32)
            self.assertTrue(
                np.array_equal(ref_f32.view(np.uint32), got_f32.view(np.uint32)),
                msg=(
                    f"{label}: float32 mismatch! max_ulp={max_ulp_diff_f32(ref_f32, got_f32)}, "
                    f"max_f64_diff={float(np.max(np.abs(ref_p - got_p))):.3e}"
                ),
            )
            max_f64 = float(np.max(np.abs(ref_p - got_p)))
            max_scale = max(1.0, float(np.max(np.abs(ref_p))))
            self.assertLess(max_f64, 1e-8 * max_scale, msg=f"{label}: excessive f64 diff {max_f64}")
        return got_ids, got_p

    def test_input_validation(self):
        rays = np.array([[0.0, 0.0, 1.0], [0.5, 0.0, 1.0], [0.0, 0.5, 1.0]], dtype=np.float64)
        d = np.array([10.0, 10.5, 20.0], dtype=np.float64)
        ids = np.array([[0, 1, 2]], dtype=np.intp)
        fb = 30000.0

        # Non-ndarray inputs
        with self.assertRaises(TypeError):
            plane_triples.candidates(rays.tolist(), d, ids, fb)
        with self.assertRaises(TypeError):
            plane_triples.candidates(rays, d.tolist(), ids, fb)
        with self.assertRaises(TypeError):
            plane_triples.candidates(rays, d, ids.tolist(), fb)
        with self.assertRaises(TypeError):
            plane_triples.candidates(rays, d, ids, True)

        # Bad shapes / dtypes
        with self.assertRaises(ValueError):
            plane_triples.candidates(rays.astype(np.float32), d, ids, fb)
        with self.assertRaises(ValueError):
            plane_triples.candidates(rays[:, :2], d, ids, fb)
        with self.assertRaises(ValueError):
            plane_triples.candidates(rays, d[:2], ids, fb)
        with self.assertRaises(ValueError):
            plane_triples.candidates(rays, d.astype(np.int32), ids, fb)
        with self.assertRaises(ValueError):
            plane_triples.candidates(rays, d, ids.astype(np.float64), fb)
        with self.assertRaises(ValueError):
            plane_triples.candidates(rays, d, ids.astype(np.bool_), fb)
        with self.assertRaises(ValueError):
            plane_triples.candidates(rays, d, ids[:, :2], fb)

        # Bad rays[:, 2]
        r_badz = rays.copy()
        r_badz[1, 2] = 0.999999999
        with self.assertRaises(ValueError):
            plane_triples.candidates(r_badz, d, ids, fb)

        # Non-finite rays / d / fb, non-positive fb
        for bad in (np.nan, np.inf, -np.inf):
            r_bad = rays.copy(); r_bad[0, 0] = bad
            with self.assertRaises(ValueError):
                plane_triples.candidates(r_bad, d, ids, fb)
            d_bad = d.copy(); d_bad[2] = bad
            with self.assertRaises(ValueError):
                plane_triples.candidates(rays, d_bad, ids, fb)
            with self.assertRaises(ValueError):
                plane_triples.candidates(rays, d, ids, bad)
        for bad_fb in (0.0, -1.0, -1e-9):
            with self.assertRaises(ValueError):
                plane_triples.candidates(rays, d, ids, bad_fb)

        # Out-of-range ids
        with self.assertRaises(ValueError):
            plane_triples.candidates(rays, d, np.array([[0, 1, 3]], dtype=np.intp), fb)
        with self.assertRaises(ValueError):
            plane_triples.candidates(rays, d, np.array([[-1, 1, 2]], dtype=np.intp), fb)
        with self.assertRaises(ValueError):
            plane_triples.candidates(
                np.empty((0, 3), dtype=np.float64),
                np.empty(0, dtype=np.float64),
                ids,
                fb,
            )

    def test_empty_and_zero_survivors(self):
        # 1. Both rays and ids empty
        raw_ids, planes = plane_triples.candidates(
            np.empty((0, 3), dtype=np.float64),
            np.empty(0, dtype=np.float64),
            np.empty((0, 3), dtype=np.intp),
            30000.0,
        )
        self.assertEqual(raw_ids.shape, (0,))
        self.assertEqual(raw_ids.dtype, np.intp)
        self.assertEqual(planes.shape, (0, 3))
        self.assertEqual(planes.dtype, np.float64)
        self.assertTrue(planes.flags.c_contiguous)

        # 2. Non-empty rays, empty ids
        rays = np.array([[0.0, 0.0, 1.0], [0.5, 0.0, 1.0], [0.0, 0.5, 1.0]], dtype=np.float64)
        d = np.array([10.0, 10.0, 20.0], dtype=np.float64)
        raw_ids, planes = plane_triples.candidates(rays, d, np.empty((0, 3), dtype=np.intp), 30000.0)
        self.assertEqual(len(raw_ids), 0)
        self.assertEqual(planes.shape, (0, 3))

        # 3. Repeated / collinear triples -> det == 0 -> empty
        ids_deg = np.array([[0, 0, 1], [0, 1, 1], [1, 2, 1], [2, 2, 2]], dtype=np.intp)
        self._assert_matches_ref(rays, d, ids_deg, 30000.0, "repeated_indices")

        # 4. Valid det > 0.01 but all planes fail direction/size (ceiling: n1 < 0)
        d_ceil = np.array([10.0, 10.0, 0.0], dtype=np.float64)
        self._assert_matches_ref(rays, d_ceil, np.array([[0, 1, 2]], dtype=np.intp), 30000.0, "all_fail_dir")

    def test_near_threshold_degenerate_and_f32_midpoints(self):
        fb = 36000.0
        lo_size = fb / 4500.0   # 8.0
        hi_size = fb / 60.0     # 600.0

        rays_list = []
        d_list = []
        ids_list = []

        def add_triple(p0, p1, p2, plane):
            base = len(rays_list)
            for a, b in (p0, p1, p2):
                rays_list.append([a, b, 1.0])
                d_list.append(a * plane[0] + b * plane[1] + plane[2])
            ids_list.append([base, base + 1, base + 2])

        valid_plane = np.array([1.2, 40.0, 18.0], dtype=np.float64)

        # A. Determinant right around 0.01 (both sides & exact)
        for eps in (-1e-12, -1e-14, -1e-15, 0.0, 1e-15, 1e-14, 1e-12, 1e-6):
            det_val = 0.01 + eps
            # Triangle with u1=0.2, v1=0.0, u2=0.1, v2=det_val/0.2 -> det = det_val
            add_triple((0.1, -0.2), (0.3, -0.2), (0.2, -0.2 + det_val / 0.2), valid_plane)
            # Negative determinant near -0.01
            add_triple((0.1, -0.2), (0.2, -0.2 + det_val / 0.2), (0.3, -0.2), valid_plane)
            # High-aspect thin triangle with large coordinates (cancellation in det)
            add_triple((1.5, 1.2), (2.5, 2.2), (3.5, 3.2 + det_val), valid_plane)

        # B. Each of the 5 normal/size gates right around threshold
        for eps in (-1e-13, -1e-15, 0.0, 1e-15, 1e-13):
            # n1 == 0.45 * size (with n0 = 0, n2 = sqrt(1 - 0.45^2) * size)
            s = 50.0
            n1 = (0.45 + eps) * s
            n2 = np.sqrt(max(0.0, s * s - n1 * n1))
            add_triple((-0.3, -0.2), (0.4, -0.1), (-0.1, 0.35), np.array([0.0, n1, n2]))

            # n2 == 0.04 * size
            n2 = (0.04 + eps) * s
            n1 = np.sqrt(max(0.0, s * s - n2 * n2))
            add_triple((-0.3, -0.2), (0.4, -0.1), (-0.1, 0.35), np.array([0.0, n1, n2]))

            # |n0| == 0.45 * size (both + and -)
            n0 = (0.45 + eps) * s
            n1 = 0.80 * s
            n2 = np.sqrt(max(0.0, s * s - n0 * n0 - n1 * n1))
            add_triple((-0.3, -0.2), (0.4, -0.1), (-0.1, 0.35), np.array([n0, n1, n2]))
            add_triple((-0.3, -0.2), (0.4, -0.1), (-0.1, 0.35), np.array([-n0, n1, n2]))

            # size == lo_size and size == hi_size
            u_dir = np.array([0.1, 0.9, 0.4242640687119285], dtype=np.float64)
            u_dir /= np.linalg.norm(u_dir)
            add_triple((-0.3, -0.2), (0.4, -0.1), (-0.1, 0.35), u_dir * (lo_size * (1.0 + eps)))
            add_triple((-0.3, -0.2), (0.4, -0.1), (-0.1, 0.35), u_dir * (hi_size * (1.0 + eps)))

        # C. Float32 half-ULP midpoint rounding stress cases
        base_f32 = np.array([2.5, 42.25, 19.75], dtype=np.float32)
        half_ulp = 0.5 * np.spacing(base_f32).astype(np.float64)
        for comp in range(3):
            for delta in (-1e-13, -1e-15, 0.0, 1e-15, 1e-13):
                p = base_f32.astype(np.float64)
                p[comp] += half_ulp[comp] + delta
                add_triple((-0.41, -0.27), (0.37, -0.19), (0.05, 0.33), p)
                # Also with near-singular small det = 0.0105
                add_triple((0.13, -0.21), (0.63, -0.21), (0.38, -0.21 + 0.0105 / 0.5), p)

        rays = np.array(rays_list, dtype=np.float64)
        d = np.array(d_list, dtype=np.float64)
        ids = np.array(ids_list, dtype=np.intp)
        self._assert_matches_ref(rays, d, ids, fb, "near_threshold_and_f32_midpoints")

    def test_noncontiguous_and_f32_disparity(self):
        rng = np.random.default_rng(7701)
        rays, d, ids, fb = synth_scene(rng, width=640, height=480, n_pts=2160, n_triples=5200)
        rays_f = np.asfortranarray(rays)
        d_f32 = np.repeat(d.astype(np.float32), 2)[::2]
        ids_f = np.asfortranarray(ids)
        for arr in (rays_f, d_f32, ids_f):
            arr.setflags(write=False)
        self._assert_matches_ref(rays_f, d_f32, ids_f, fb, "noncontig_readonly_f32d")

    def test_realistic_camera_sweep_exactness(self):
        """Test 60 randomized realistic VGA/HD camera scenes (312,000 triples total)."""
        rng = np.random.default_rng(20270103)
        total_kept = 0
        max_f64_diff = 0.0
        for trial in range(60):
            if trial % 2 == 0:
                w, h, n_pts = 640, 480, 2160
            else:
                w, h, n_pts = 1280, 720, 6420
            out_frac = float(rng.choice([0.0, 0.15, 0.30, 0.55, 0.80]))
            rays, d, ids, fb = synth_scene(
                rng, width=w, height=h, n_pts=n_pts, n_triples=5200, outlier_frac=out_frac
            )
            _, got_p = self._assert_matches_ref(rays, d, ids, fb, f"trial_{trial}_{w}x{h}")
            ref_ids, ref_p = ref_candidates(rays, d, ids, fb)
            total_kept += len(ref_ids)
            if len(ref_p):
                max_f64_diff = max(max_f64_diff, float(np.max(np.abs(ref_p - got_p))))
        print(
            f"\n[sweep] 60 scenes (312,000 triples): total_kept={total_kept}, "
            f"raw_ids_exact=100%, f32_bitwise_exact=100%, max_f64_diff={max_f64_diff:.3e}"
        )


def run_ab_ba_benchmark() -> bool:
    rng = np.random.default_rng(44013)
    cases = [
        ("VGA_clean", 640, 480, 2160, 520.0, 65.0, 0.10),
        ("VGA_mixed", 640, 480, 2160, 520.0, 65.0, 0.35),
        ("VGA_clutter", 640, 480, 2160, 520.0, 65.0, 0.75),
        ("HD_clean", 1280, 720, 6420, 1040.0, 65.0, 0.10),
        ("HD_mixed", 1280, 720, 6420, 1040.0, 65.0, 0.35),
        ("HD_clutter", 1280, 720, 6420, 1040.0, 65.0, 0.75),
    ]
    print()
    header = (
        f"{'Scene':<13} {'Kept':>5} {'IDsEq':<6} {'F32Eq':<6} {'MaxF64':>9} "
        f"{'RefP50(ms)':>10} {'RefPk(ms)':>10} {'NewP50(ms)':>10} {'NewPk(ms)':>10} {'Speedup':>8}"
    )
    print(header)
    print("-" * len(header))

    all_ok = True
    rounds = 80
    for name, w, h, n_pts, fx, base_mm, out_f in cases:
        rays, d, ids, fb = synth_scene(
            rng, width=w, height=h, n_pts=n_pts, n_triples=5200,
            fx=fx, baseline_mm=base_mm, outlier_frac=out_f,
        )
        # Warmup
        for _ in range(8):
            ref_candidates(rays, d, ids, fb)
            plane_triples.candidates(rays, d, ids, fb)

        t_ref = []
        t_new = []
        ids_eq = True
        f32_eq = True
        max_f64 = 0.0
        kept = 0
        for i in range(rounds):
            if (i & 1) == 0:
                t0 = time.perf_counter(); r_ids, r_p = ref_candidates(rays, d, ids, fb); t1 = time.perf_counter()
                t2 = time.perf_counter(); n_ids, n_p = plane_triples.candidates(rays, d, ids, fb); t3 = time.perf_counter()
            else:
                t2 = time.perf_counter(); n_ids, n_p = plane_triples.candidates(rays, d, ids, fb); t3 = time.perf_counter()
                t0 = time.perf_counter(); r_ids, r_p = ref_candidates(rays, d, ids, fb); t1 = time.perf_counter()
            t_ref.append((t1 - t0) * 1e3)
            t_new.append((t3 - t2) * 1e3)
            kept = len(r_ids)
            if not np.array_equal(r_ids, n_ids):
                ids_eq = False
            elif len(r_p):
                if not np.array_equal(r_p.astype(np.float32).view(np.uint32), n_p.astype(np.float32).view(np.uint32)):
                    f32_eq = False
                max_f64 = max(max_f64, float(np.max(np.abs(r_p - n_p))))

        all_ok = all_ok and ids_eq and f32_eq
        rp50, rpk = float(np.median(t_ref)), float(np.max(t_ref))
        np50, npk = float(np.median(t_new)), float(np.max(t_new))
        print(
            f"{name:<13} {kept:>5d} {str(ids_eq):<6} {str(f32_eq):<6} {max_f64:>9.2e} "
            f"{rp50:>10.3f} {rpk:>10.3f} {np50:>10.3f} {npk:>10.3f} {rp50 / np50:>7.2f}x"
        )
    return all_ok


def main() -> int:
    t0 = time.perf_counter()
    suite = unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__])
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    bench_ok = run_ab_ba_benchmark() if result.wasSuccessful() else False
    elapsed = time.perf_counter() - t0
    rss = peak_rss_mib()
    print(f"\n[test_triples] elapsed={elapsed:.2f}s, peak_rss={rss:.1f} MiB (<{MAX_MEM_MIB:.0f} MiB)")
    if rss >= MAX_MEM_MIB:
        print(f"[test_triples] FAIL: peak RSS {rss:.1f} MiB >= {MAX_MEM_MIB} MiB", file=sys.stderr)
        return 1
    return 0 if (result.wasSuccessful() and bench_ok) else 1


if __name__ == "__main__":
    raise SystemExit(main())
