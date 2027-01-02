#!/usr/bin/env python3
"""Comprehensive single-threaded verification & unit tests for V21 floor_kernel.

Usage (from repository root D:\\FPGA):
    python -B -X utf8 verification/v21_verify/floor_kernel/test_floor_kernel.py
"""
from __future__ import annotations

import ctypes
import json
import os
import shutil
import struct
import subprocess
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

from software.host_pc.geometry_v11.v21 import floor_kernel  # noqa: E402
from software.host_pc.geometry_v11.v21.floor_kernel import FloorKernelError, _abi, _loader  # noqa: E402

MAX_MEM_MIB = 300.0
MAX_TIME_SEC = 120.0


def ref_score(
    r: np.ndarray,
    pv: np.ndarray,
    cols: np.ndarray,
    errs: np.ndarray,
    wt: np.ndarray,
) -> np.ndarray:
    """Verbatim reference from software/host_pc/geometry_v11/v19/support_cold_fast.py."""
    tile = r @ pv.T.astype("f")
    tile -= cols
    tile /= errs
    tile *= tile
    np.subtract(1.0, tile, out=tile)
    np.maximum(0.0, tile, out=tile)
    return tile.T @ wt


def max_ulp_diff_f32(a: np.ndarray, b: np.ndarray) -> int:
    au = a.view(np.uint32).astype(np.int64)
    bu = b.view(np.uint32).astype(np.int64)
    # Ordered signed-magnitude mapping for finite float32.
    ao = np.where((au & 0x80000000) != 0, 0x80000000 - au, au)
    bo = np.where((bu & 0x80000000) != 0, 0x80000000 - bu, bu)
    return int(np.max(np.abs(ao - bo)))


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


def make_synthetic_problem(rng: np.random.Generator, n_rows: int, k_cols: int):
    """Generate realistic support-plane voting tensors with fixed RNG."""
    # Pinhole-like normalized rays: x, y in [-0.8, 0.8], z = 1.0
    r = np.empty((n_rows, 3), dtype=np.float32)
    r[:, 0] = rng.uniform(-0.8, 0.8, size=n_rows).astype(np.float32)
    r[:, 1] = rng.uniform(-0.6, 0.6, size=n_rows).astype(np.float32)
    r[:, 2] = 1.0

    # True ground plane disparity model plus noise
    true_plane = np.array([0.05, 18.5, 12.0], dtype=np.float64)
    d_base = r.astype(np.float64) @ true_plane + rng.normal(0.0, 0.35, size=n_rows)
    d_base = np.clip(d_base, 2.0, 90.0)
    cols = d_base[:, None].astype(np.float32)
    errs = np.clip(0.013 * d_base, 0.12, 0.50)[:, None].astype(np.float32)
    wt = rng.choice(
        np.array([0.65, 0.85, 1.25, 1.45], dtype=np.float32), size=n_rows
    )

    # Candidate planes around the ground plane + outliers
    pv = np.empty((k_cols, 3), dtype=np.float64)
    pv[:, 0] = true_plane[0] + rng.normal(0.0, 0.4, size=k_cols)
    pv[:, 1] = true_plane[1] + rng.normal(0.0, 1.2, size=k_cols)
    pv[:, 2] = true_plane[2] + rng.normal(0.0, 1.2, size=k_cols)
    return r, pv, cols, errs, wt


class TestFloorKernelImportAndSecurity(unittest.TestCase):
    def test_import_has_no_side_effects(self):
        """Importing floor_kernel must not load the DLL or touch .sim_out."""
        code = (
            "import sys\n"
            "from software.host_pc.geometry_v11.v21 import floor_kernel\n"
            "from software.host_pc.geometry_v11.v21.floor_kernel import _loader\n"
            "assert len(_loader._LOADED_HANDLES) == 0, 'DLL loaded on import!'\n"
            "assert set(floor_kernel.__all__) == {'prepare', 'FloorKernelError'}\n"
            "print('IMPORT_OK')\n"
        )
        proc = subprocess.run(
            [sys.executable, "-B", "-X", "utf8", "-c", code],
            cwd=str(_REPO_ROOT),
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stderr)
        self.assertIn("IMPORT_OK", proc.stdout)

    def test_prepare_public_entrypoint(self):
        score = floor_kernel.prepare()
        self.assertTrue(callable(score))
        self.assertEqual(score.abi_version, _abi.EXPECTED_ABI_VERSION)
        self.assertEqual(
            score.simd_flags & _abi.REQUIRED_SIMD_FLAGS, _abi.REQUIRED_SIMD_FLAGS
        )
        # Re-calling prepare() succeeds and reuses verified handle cleanly.
        score2 = floor_kernel.prepare()
        self.assertEqual(score.dll_sha256, score2.dll_sha256)

    def test_security_rejections_before_load(self):
        """Verify missing, tampered, stale, wrong-ABI, wrong-bits, bad-PE, bad-path fail cleanly."""
        tmp_root = _abi.BUILD_DIR / "_unit_test_tmp"
        if tmp_root.exists():
            shutil.rmtree(tmp_root)
        tmp_root.mkdir(parents=True)
        try:
            # 1. Missing directory
            with self.assertRaises(FloorKernelError):
                _loader._prepare_at(tmp_root / "nonexistent", _abi.KERNEL_DIR)

            def make_case_dir(name: str) -> Path:
                d = tmp_root / name
                d.mkdir()
                shutil.copy2(_abi.DLL_PATH, d / _abi.DLL_NAME)
                shutil.copy2(_abi.MANIFEST_PATH, d / _abi.MANIFEST_NAME)
                return d

            # 2. Missing DLL
            d_nodll = make_case_dir("nodll")
            (d_nodll / _abi.DLL_NAME).unlink()
            with self.assertRaises(FloorKernelError):
                _loader._prepare_at(d_nodll, _abi.KERNEL_DIR)

            # 3. Missing manifest
            d_noman = make_case_dir("noman")
            (d_noman / _abi.MANIFEST_NAME).unlink()
            with self.assertRaises(FloorKernelError):
                _loader._prepare_at(d_noman, _abi.KERNEL_DIR)

            # 4. Tampered DLL bytes (SHA-256 mismatch)
            d_badsha = make_case_dir("badsha")
            raw = bytearray((d_badsha / _abi.DLL_NAME).read_bytes())
            raw[-1] ^= 0xFF
            (d_badsha / _abi.DLL_NAME).write_bytes(bytes(raw))
            with self.assertRaises(FloorKernelError):
                _loader._prepare_at(d_badsha, _abi.KERNEL_DIR)

            # 5. Wrong ABI version in manifest
            d_badabi = make_case_dir("badabi")
            m = json.loads((d_badabi / _abi.MANIFEST_NAME).read_text(encoding="utf-8"))
            m["abi_version"] = _abi.EXPECTED_ABI_VERSION + 99
            (d_badabi / _abi.MANIFEST_NAME).write_text(json.dumps(m), encoding="utf-8")
            with self.assertRaises(FloorKernelError):
                _loader._prepare_at(d_badabi, _abi.KERNEL_DIR)

            # 6. Wrong pointer width (32-bit) in manifest
            d_badbits = make_case_dir("badbits")
            m = json.loads((d_badbits / _abi.MANIFEST_NAME).read_text(encoding="utf-8"))
            m["pointer_bits"] = 32
            (d_badbits / _abi.MANIFEST_NAME).write_text(json.dumps(m), encoding="utf-8")
            with self.assertRaises(FloorKernelError):
                _loader._prepare_at(d_badbits, _abi.KERNEL_DIR)

            # 7. Wrong dll_relpath in manifest
            d_badpath = make_case_dir("badpath")
            m = json.loads((d_badpath / _abi.MANIFEST_NAME).read_text(encoding="utf-8"))
            m["dll_relpath"] = "C:/Windows/Temp/evil.dll"
            (d_badpath / _abi.MANIFEST_NAME).write_text(json.dumps(m), encoding="utf-8")
            with self.assertRaises(FloorKernelError):
                _loader._prepare_at(d_badpath, _abi.KERNEL_DIR)

            # 8. Stale sources_digest in manifest
            d_stale = make_case_dir("stale")
            m = json.loads((d_stale / _abi.MANIFEST_NAME).read_text(encoding="utf-8"))
            m["sources_digest"] = "0" * 64
            (d_stale / _abi.MANIFEST_NAME).write_text(json.dumps(m), encoding="utf-8")
            with self.assertRaises(FloorKernelError):
                _loader._prepare_at(d_stale, _abi.KERNEL_DIR)

            # 9. Non-PE / 32-bit fake DLL even if SHA-256 matches manifest
            d_fakepe = make_case_dir("fakepe")
            fake_bytes = b"NOT_A_PE_DLL" * 64
            (d_fakepe / _abi.DLL_NAME).write_bytes(fake_bytes)
            m = json.loads((d_fakepe / _abi.MANIFEST_NAME).read_text(encoding="utf-8"))
            m["dll_sha256"] = _abi.sha256_bytes(fake_bytes)
            m["dll_size"] = len(fake_bytes)
            (d_fakepe / _abi.MANIFEST_NAME).write_text(json.dumps(m), encoding="utf-8")
            with self.assertRaises(FloorKernelError):
                _loader._prepare_at(d_fakepe, _abi.KERNEL_DIR)

            # 10. Crafted 32-bit PE header (Machine=0x014c) rejected BEFORE LoadLibrary
            d_pe32 = make_case_dir("pe32")
            buf = bytearray(0x200)
            buf[0:2] = b"MZ"
            struct.pack_into("<I", buf, 0x3C, 0x80)
            buf[0x80:0x84] = b"PE\x00\x00"
            struct.pack_into("<HHIIIHH", buf, 0x84, 0x014C, 1, 0, 0, 0, 0xE0, 0x2000)
            struct.pack_into("<H", buf, 0x98, 0x010B)
            (d_pe32 / _abi.DLL_NAME).write_bytes(bytes(buf))
            m = json.loads((d_pe32 / _abi.MANIFEST_NAME).read_text(encoding="utf-8"))
            m["dll_sha256"] = _abi.sha256_bytes(bytes(buf))
            m["dll_size"] = len(buf)
            (d_pe32 / _abi.MANIFEST_NAME).write_text(json.dumps(m), encoding="utf-8")
            with self.assertRaises(FloorKernelError):
                _loader._prepare_at(d_pe32, _abi.KERNEL_DIR)
        finally:
            if tmp_root.exists():
                shutil.rmtree(tmp_root)


class TestFloorKernelCorrectnessAndSafety(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.score = floor_kernel.prepare()

    def _assert_bitwise_equal(self, r, pv, cols, errs, wt, label: str = ""):
        expected = ref_score(r, pv, cols, errs, wt)
        actual = self.score(r, pv, cols, errs, wt)
        self.assertEqual(actual.dtype, np.float32, msg=label)
        self.assertEqual(actual.shape, expected.shape, msg=label)
        self.assertTrue(
            np.array_equal(expected.view(np.uint32), actual.view(np.uint32)),
            msg=(
                f"{label}: bitwise mismatch! max_abs={np.max(np.abs(expected - actual)):.3e} "
                f"max_ulp={max_ulp_diff_f32(expected, actual)}"
            ),
        )
        self.assertEqual(int(expected.argmax()), int(actual.argmax()), msg=f"{label}: winner mismatch")

    def test_required_vga_and_hd_shapes(self):
        rng = np.random.default_rng(44013)
        for name, n_rows in (("VGA", 2160), ("HD", 6420)):
            for k_cols in (1, 7, 191, 192):
                r, pv, cols, errs, wt = make_synthetic_problem(rng, n_rows, k_cols)
                self._assert_bitwise_equal(r, pv, cols, errs, wt, f"{name}_N{n_rows}_K{k_cols}")

    def test_tail_and_small_shapes(self):
        rng = np.random.default_rng(77123)
        for n_rows in (1, 2, 3, 7, 8, 9, 15, 16, 17, 75):
            for k_cols in (1, 2, 3, 4, 5, 6, 7, 8, 9, 15, 16, 17, 31, 32, 33, 191, 192):
                r, pv, cols, errs, wt = make_synthetic_problem(rng, n_rows, k_cols)
                self._assert_bitwise_equal(r, pv, cols, errs, wt, f"N{n_rows}_K{k_cols}")

    def test_near_threshold_and_exact_ties(self):
        """Exercise |err| right around 0, 1-1ULP, 1, 1+1ULP, and exact tied candidate planes."""
        rng = np.random.default_rng(99881)
        for n_rows in (2160, 6420):
            r = np.zeros((n_rows, 3), dtype=np.float32)
            r[:, 2] = 1.0  # r @ pv.T == pv[:, 2] exactly for every row
            cols = np.full((n_rows, 1), 10.0, dtype=np.float32)
            errs = np.full((n_rows, 1), 0.25, dtype=np.float32)
            wt = rng.choice(np.array([0.65, 0.85, 1.25, 1.45], dtype=np.float32), size=n_rows)

            one_f32 = np.float32(1.0)
            ulp_down = np.nextafter(one_f32, np.float32(0.0))
            ulp_up = np.nextafter(one_f32, np.float32(2.0))
            # Construct candidate z values that yield err in {-1-ulp, -1, -1+ulp, 0, 1-ulp, 1, 1+ulp}
            # plus exact duplicates to force exact score ties!
            base_offsets = [
                0.0,
                -0.25 * float(ulp_up),
                -0.25,
                -0.25 * float(ulp_down),
                0.25 * float(ulp_down),
                0.25,
                0.25 * float(ulp_up),
                -0.5,
                0.5,
                -0.25 * float(ulp_down),  # exact tie with index 3
                0.25 * float(ulp_down),   # exact tie with index 4
                0.0,                      # exact tie with index 0 (winner!)
            ]
            for k_cols in (1, 7, 191, 192):
                pv = np.zeros((k_cols, 3), dtype=np.float64)
                for j in range(k_cols):
                    off = base_offsets[j % len(base_offsets)]
                    pv[j, 2] = 10.0 + off
                self._assert_bitwise_equal(r, pv, cols, errs, wt, f"near_thresh_ties_N{n_rows}_K{k_cols}")

            # Also verify exact tie-breaking with identical duplicate rows in realistic random pv
            r2, pv2, cols2, errs2, wt2 = make_synthetic_problem(rng, n_rows, 192)
            # Duplicate the winning plane at multiple positions (including tail slots 190, 191)
            ref0 = ref_score(r2, pv2, cols2, errs2, wt2)
            best_idx = int(ref0.argmax())
            for dup_idx in (0, 7, 63, 190, 191):
                pv2[dup_idx] = pv2[best_idx]
            self._assert_bitwise_equal(r2, pv2, cols2, errs2, wt2, f"dup_winner_ties_N{n_rows}")

    def test_multi_batch_full_sweep(self):
        """Replicate support.seed()'s 192-chunk sweep over 2000 candidates (including 80-col tail)."""
        rng = np.random.default_rng(5150)
        for n_rows in (2160, 6420):
            r, norm, cols, errs, wt = make_synthetic_problem(rng, n_rows, 2000)
            best_ref, plane_ref = -1.0, None
            best_new, plane_new = -1.0, None
            for start in range(0, len(norm), 192):
                pv = norm[start : start + 192]
                m_ref = ref_score(r, pv, cols, errs, wt)
                m_new = self.score(r, pv, cols, errs, wt)
                self.assertTrue(np.array_equal(m_ref.view(np.uint32), m_new.view(np.uint32)))
                p_ref = int(m_ref.argmax())
                p_new = int(m_new.argmax())
                self.assertEqual(p_ref, p_new)
                if m_ref[p_ref] > best_ref:
                    best_ref = m_ref[p_ref]
                    plane_ref = pv[p_ref]
                if m_new[p_new] > best_new:
                    best_new = m_new[p_new]
                    plane_new = pv[p_new]
            self.assertEqual(best_ref, best_new)
            self.assertTrue(np.array_equal(plane_ref, plane_new))

    def test_noncontiguous_and_readonly_views(self):
        rng = np.random.default_rng(31415)
        r0, pv0, cols0, errs0, wt0 = make_synthetic_problem(rng, 2160, 191)
        r_f = np.asfortranarray(r0)
        pv_f = np.asfortranarray(pv0)
        cols_s = np.repeat(cols0, 2, axis=0)[::2]
        errs_s = np.repeat(errs0, 3, axis=0)[::3]
        wt_s = np.repeat(wt0, 2)[::2]
        for arr in (r_f, pv_f, cols_s, errs_s, wt_s):
            arr.setflags(write=False)
        self._assert_bitwise_equal(r_f, pv_f, cols_s, errs_s, wt_s, "noncontig_readonly")

    def test_unaligned_but_contiguous(self):
        rng = np.random.default_rng(3073)
        samples = []
        for a in make_synthetic_problem(rng, 130, 17):
            b = np.ndarray(a.shape, dtype=a.dtype, buffer=bytearray(a.nbytes + 1), offset=1)
            b[...] = a
            b.setflags(write=False)
            self.assertTrue(b.flags.c_contiguous)
            self.assertFalse(b.flags.aligned)
            samples.append(b)
        self._assert_bitwise_equal(*samples, "unaligned")

    def test_input_validation_types_shapes_values(self):
        rng = np.random.default_rng(6060)
        r, pv, cols, errs, wt = make_synthetic_problem(rng, 64, 16)

        # Wrong container types
        with self.assertRaises(TypeError):
            self.score(r.tolist(), pv, cols, errs, wt)
        with self.assertRaises(TypeError):
            self.score(r, None, cols, errs, wt)

        # Wrong dtypes & non-native byte order
        with self.assertRaises(TypeError):
            self.score(r.astype(np.float64), pv, cols, errs, wt)
        with self.assertRaises(TypeError):
            self.score(r, pv.astype(np.float32), cols, errs, wt)
        with self.assertRaises(TypeError):
            self.score(r, pv, cols.astype(np.float64), errs, wt)
        with self.assertRaises(TypeError):
            self.score(r, pv, cols, errs.astype(np.int32), wt)
        with self.assertRaises(TypeError):
            self.score(r.astype(">f4"), pv, cols, errs, wt)

        # Wrong shapes & out-of-range K / N
        with self.assertRaises(ValueError):
            self.score(r[:, :2], pv, cols, errs, wt)
        with self.assertRaises(ValueError):
            self.score(r, pv[:, :2], cols, errs, wt)
        with self.assertRaises(ValueError):
            self.score(np.empty((0, 3), dtype=np.float32), pv, np.empty((0, 1), dtype=np.float32), np.empty((0, 1), dtype=np.float32), np.empty((0,), dtype=np.float32))
        with self.assertRaises(ValueError):
            self.score(r, np.empty((0, 3), dtype=np.float64), cols, errs, wt)
        with self.assertRaises(ValueError):
            self.score(r, np.zeros((193, 3), dtype=np.float64), cols, errs, wt)
        with self.assertRaises(ValueError):
            self.score(r, pv, cols[:, 0], errs, wt)
        with self.assertRaises(ValueError):
            self.score(r, pv, cols, errs[:-1], wt)
        with self.assertRaises(ValueError):
            self.score(r, pv, cols, errs, wt[:, None])

        # Invalid numeric values: NaN / Inf in all 5 arrays, and errs <= 0
        for bad_val in (np.nan, np.inf, -np.inf):
            r_bad = r.copy(); r_bad[10, 1] = bad_val
            with self.assertRaises(ValueError):
                self.score(r_bad, pv, cols, errs, wt)

            pv_bad = pv.copy(); pv_bad[3, 2] = bad_val
            with self.assertRaises(ValueError):
                self.score(r, pv_bad, cols, errs, wt)

            c_bad = cols.copy(); c_bad[7, 0] = bad_val
            with self.assertRaises(ValueError):
                self.score(r, pv, c_bad, errs, wt)

            e_bad = errs.copy(); e_bad[5, 0] = bad_val
            with self.assertRaises(ValueError):
                self.score(r, pv, cols, e_bad, wt)

            w_bad = wt.copy(); w_bad[12] = bad_val
            with self.assertRaises(ValueError):
                self.score(r, pv, cols, errs, w_bad)

        for bad_err in (0.0, -0.0, -1e-6, -1.0):
            e_bad = errs.copy(); e_bad[19, 0] = bad_err
            with self.assertRaises(ValueError):
                self.score(r, pv, cols, e_bad, wt)

    def test_c_api_boundary_guards(self):
        """Directly probe C ABI guards: null pointers, K=0/193, size_t overflow, aliased buffers."""
        dll, _, _ = _loader._load_verified_dll(_abi.BUILD_DIR, _abi.KERNEL_DIR)
        fn_fuse = dll.floor_kernel_fuse_tile_f32
        fn_val = dll.floor_kernel_validate_inputs_f32_f64

        tile = np.zeros((16, 8), dtype=np.float32)
        cols = np.zeros((16,), dtype=np.float32)
        errs = np.ones((16,), dtype=np.float32)
        tp = tile.__array_interface__["data"][0]
        cp = cols.__array_interface__["data"][0]
        ep = errs.__array_interface__["data"][0]

        # Null pointers
        self.assertEqual(int(fn_fuse(0, cp, ep, 16, 8)), -1)
        self.assertEqual(int(fn_fuse(tp, 0, ep, 16, 8)), -1)
        self.assertEqual(int(fn_fuse(tp, cp, 0, 16, 8)), -1)
        self.assertEqual(int(fn_val(0, cp, cp, ep, cp, 16, 8)), -1)

        # Invalid dims
        self.assertEqual(int(fn_fuse(tp, cp, ep, 0, 8)), -2)
        self.assertEqual(int(fn_fuse(tp, cp, ep, 16, 0)), -2)
        self.assertEqual(int(fn_fuse(tp, cp, ep, 16, 193)), -2)

        # size_t multiplication overflow
        huge_n = (1 << 63) + 1
        self.assertEqual(int(fn_fuse(tp, cp, ep, huge_n, 8)), -3)
        self.assertEqual(int(fn_val(tp, tp, cp, ep, cp, huge_n, 8)), -3)

        # Pointer aliasing / overlap between tile and cols/errs
        self.assertEqual(int(fn_fuse(tp, tp, ep, 16, 8)), -4)
        self.assertEqual(int(fn_fuse(tp, cp, tp, 16, 8)), -4)
        sub_ptr = tile[4:].__array_interface__["data"][0]
        self.assertEqual(int(fn_fuse(tp, sub_ptr, ep, 16, 8)), -4)


def main() -> int:
    t0 = time.perf_counter()
    suite = unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__])
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    elapsed = time.perf_counter() - t0
    rss = peak_rss_mib()
    print(f"[test] elapsed={elapsed:.2f}s (<{MAX_TIME_SEC:.0f}s), peak_rss={rss:.1f} MiB (<{MAX_MEM_MIB:.0f} MiB)")
    if elapsed >= MAX_TIME_SEC:
        print(f"[test] FAIL: exceeded time budget {MAX_TIME_SEC}s", file=sys.stderr)
        return 1
    if rss >= MAX_MEM_MIB:
        print(f"[test] FAIL: exceeded memory budget {MAX_MEM_MIB} MiB", file=sys.stderr)
        return 1
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    raise SystemExit(main())
