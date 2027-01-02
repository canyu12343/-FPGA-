#!/usr/bin/env python3
"""Single-threaded synthetic verification & timing comparison for V21 still_kernel.

Usage (from repository root D:\\FPGA):
    python -B -X utf8 verification/v21_verify/still_kernel/test_still_kernel.py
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

os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"
os.environ["MKL_NUM_THREADS"] = "1"
os.environ["NUMEXPR_NUM_THREADS"] = "1"

import cv2  # noqa: E402
import numpy as np  # noqa: E402

cv2.setNumThreads(1)

_THIS_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _THIS_DIR.parents[2]
_HOST_PC = _REPO_ROOT / "software" / "host_pc"
if str(_HOST_PC) not in sys.path:
    sys.path.insert(0, str(_HOST_PC))

from geometry_v11 import burst  # noqa: E402
from geometry_v11.v21 import still_kernel  # noqa: E402

MAX_MEM_MIB = 180.0
DTYPE = still_kernel.FRAME_DTYPE


def ref_compare(a: np.ndarray, b: np.ndarray) -> tuple[float, float]:
    """Exact original comparison using burst.change(a[field].copy(), b[field].copy())."""
    return (
        float(burst.change(a["raw_left"].copy(), b["raw_left"].copy())),
        float(burst.change(a["raw_right"].copy(), b["raw_right"].copy())),
    )


def make_frame(
    left_u8: np.ndarray,
    right_u8: np.ndarray,
    *,
    rng: np.random.Generator | None = None,
) -> np.ndarray:
    """Pack raw_left/raw_right into a read-only C-contiguous native DTYPE frame."""
    h, w = left_u8.shape
    arr = np.zeros((h, w), dtype=DTYPE)
    arr["raw_left"] = left_u8
    arr["raw_right"] = right_u8
    # Fill unused bytes (2..6) with distinct patterns to prove they are ignored.
    if rng is not None:
        arr["left"] = rng.integers(0, 256, (h, w), dtype=np.uint8)
        arr["right"] = rng.integers(0, 256, (h, w), dtype=np.uint8)
        arr["disp_q"] = rng.integers(0, 65536, (h, w), dtype=np.uint16)
        arr["conf"] = rng.integers(0, 256, (h, w), dtype=np.uint8)
    arr.flags.writeable = False
    return arr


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
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    k32.GetCurrentProcess.restype = ctypes.c_void_p
    psapi = ctypes.WinDLL("psapi", use_last_error=True)
    psapi.GetProcessMemoryInfo.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_uint32]
    psapi.GetProcessMemoryInfo.restype = ctypes.c_int
    if psapi.GetProcessMemoryInfo(k32.GetCurrentProcess(), ctypes.byref(pmc), pmc.cb):
        return pmc.PeakWorkingSetSize / (1024.0 * 1024.0)
    return 0.0


def iter_synthetic_cases(shape: tuple[int, int], seed: int):
    h, w = shape
    rng = np.random.default_rng(seed)

    # 1. Pure gray (identical & exact +4 uniform offset)
    g128 = np.full((h, w), 128, dtype=np.uint8)
    g132 = np.full((h, w), 132, dtype=np.uint8)
    yield ("pure_gray_zero", make_frame(g128, g128, rng=rng), make_frame(g128, g128, rng=rng))
    yield ("pure_gray_eq1", make_frame(g132, g128, rng=rng), make_frame(g128, g132, rng=rng))
    del g132

    # 2. Single-eye local patch (left static, right 6x6 patch = +9 exact vs +10 fail)
    r_local_eq = g128.copy()
    r_local_eq[60:66, 90:96] = 137  # +9 -> peak=9.0 -> score=1.0
    l_local_gt = g128.copy()
    l_local_gt[120:126, 200:206] = 118  # -10 -> peak=10.0 -> score=10/9 > 1.0
    yield ("single_eye_local", make_frame(g128, r_local_eq), make_frame(l_local_gt, g128))
    del g128, r_local_eq, l_local_gt

    # 3. Gradient (smooth 2D ramp + slight shift & tilt)
    yy = np.arange(h, dtype=np.int32)[:, None]
    xx = np.arange(w, dtype=np.int32)[None, :]
    grad_l = ((xx * 180) // w + (yy * 60) // h).astype(np.uint8)
    grad_r = (((w - 1 - xx) * 160) // w + (yy * 80) // h).astype(np.uint8)
    grad_l2 = np.clip(grad_l.astype(np.int16) + ((xx > w // 2).astype(np.int16) * 2), 0, 255).astype(np.uint8)
    grad_r2 = np.clip(grad_r.astype(np.int16) - 3, 0, 255).astype(np.uint8)
    yield ("gradient", make_frame(grad_l, grad_r), make_frame(grad_l2, grad_r2))
    del grad_l, grad_r, grad_l2, grad_r2

    # 4. Odd/even boundaries: spikes at edges (0..5, H-6..H-1, W-6..W-1) & stride-3 grid
    b_l1 = np.full((h, w), 100, dtype=np.uint8)
    b_l2 = b_l1.copy()
    b_l2[0:6, 0:6] = 112        # very first 6x6 window (ry=0, rx=0)
    b_l2[h - 6 : h, w - 6 : w] = 85  # very last 6x6 window (ry=rows-1, rx=cols-1)
    b_r1 = np.full((h, w), 100, dtype=np.uint8)
    b_r2 = b_r1.copy()
    b_r2[1:7, 1:7] = 120        # odd offset straddling 2x2 grid
    b_r2[h - 1, w - 1] = 250    # single corner pixel
    b_r2[0, 1] = 0              # top odd edge pixel
    yield ("odd_even_boundary", make_frame(b_l1, b_r1), make_frame(b_l2, b_r2))
    del b_l1, b_l2, b_r1, b_r2

    # 5. Random noise (low sigma < 1, medium/high sigma > 1, plus noise + local outlier)
    base_l = rng.integers(30, 225, (h, w), dtype=np.uint8)
    base_r = rng.integers(30, 225, (h, w), dtype=np.uint8)
    n_l = np.clip(base_l.astype(np.int16) + rng.integers(-3, 4, (h, w)), 0, 255).astype(np.uint8)
    n_r = np.clip(base_r.astype(np.int16) + rng.integers(-14, 15, (h, w)), 0, 255).astype(np.uint8)
    n_r[h // 2 : h // 2 + 12, w // 2 : w // 2 + 12] = np.clip(
        n_r[h // 2 : h // 2 + 12, w // 2 : w // 2 + 12].astype(np.int16) + 25, 0, 255
    ).astype(np.uint8)
    yield ("random_noise", make_frame(base_l, base_r, rng=rng), make_frame(n_l, n_r, rng=rng))
    del base_l, base_r, n_l, n_r

    # 6. Uniform brightness offset right around threshold <= 1.0:
    #    left:  4 - 1/36 = 3.9722... (score = 0.993055... <= 1.0)
    #    right: 4 + 1/36 = 4.0277... (score = 1.006944... >  1.0)
    u_base = np.full((h, w), 100, dtype=np.uint8)
    u_below = np.full((h, w), 104, dtype=np.uint8)
    u_below[0::6, 0::6] = 103   # every 6x6 window loses exactly 1 -> mean = 4 - 1/36
    u_above = np.full((h, w), 104, dtype=np.uint8)
    u_above[0::6, 0::6] = 105   # every 6x6 window gains exactly 1 -> mean = 4 + 1/36
    yield ("bright_near_thresh", make_frame(u_below, u_above), make_frame(u_base, u_base))


class TestStillKernel(unittest.TestCase):
    def test_import_has_no_side_effects(self):
        code = (
            "import sys\n"
            f"sys.path.insert(0, {str(_HOST_PC)!r})\n"
            "from geometry_v11.v21 import still_kernel\n"
            "assert still_kernel._CACHED_FN is None\n"
            "assert len(still_kernel._LOADED_HANDLES) == 0\n"
            "print('IMPORT_CLEAN')\n"
        )
        proc = subprocess.run(
            [sys.executable, "-B", "-X", "utf8", "-c", code],
            cwd=str(_REPO_ROOT),
            capture_output=True,
            text=True,
            check=False,
        )
        self.assertEqual(proc.returncode, 0, msg=proc.stderr)
        self.assertIn("IMPORT_CLEAN", proc.stdout)

    def test_input_contract_rejections(self):
        ok = make_frame(np.zeros((480, 640), np.uint8), np.zeros((480, 640), np.uint8))
        hd = make_frame(np.zeros((720, 1280), np.uint8), np.zeros((720, 1280), np.uint8))

        # Writable buffer rejected
        w_arr = np.zeros((480, 640), dtype=DTYPE)
        with self.assertRaises(ValueError):
            still_kernel.compare(w_arr, ok)
        with self.assertRaises(ValueError):
            still_kernel.compare(ok, w_arr)

        # Broadcast view (0-stride) rejected
        one_row = np.zeros((1, 640), dtype=DTYPE)
        bcast = np.broadcast_to(one_row, (480, 640))
        with self.assertRaises(ValueError):
            still_kernel.compare(bcast, ok)

        # Non-contiguous / transposed layout rejected
        f_arr = np.asfortranarray(ok)
        f_arr.flags.writeable = False
        with self.assertRaises(ValueError):
            still_kernel.compare(f_arr, ok)

        # Shape mismatch & unsupported shape
        with self.assertRaises(ValueError):
            still_kernel.compare(ok, hd)
        small = np.zeros((240, 320), dtype=DTYPE)
        small.flags.writeable = False
        with self.assertRaises(ValueError):
            still_kernel.compare(small, small)

        # Wrong / misaligned / padded dtype
        bad_dt_align = np.dtype(DTYPE.descr, align=True)
        a_pad = np.zeros((480, 640), dtype=bad_dt_align)
        a_pad.flags.writeable = False
        with self.assertRaises(TypeError):
            still_kernel.compare(a_pad, ok)

        bad_dt_be = np.dtype(
            [("raw_left", "u1"), ("raw_right", "u1"), ("left", "u1"), ("right", "u1"), ("disp_q", ">u2"), ("conf", "u1")]
        )
        a_be = np.zeros((480, 640), dtype=bad_dt_be)
        a_be.flags.writeable = False
        with self.assertRaises(TypeError):
            still_kernel.compare(a_be, ok)

        # Non-ndarray
        with self.assertRaises(TypeError):
            still_kernel.compare(None, ok)

    def test_loader_security_rejections(self):
        tmp = still_kernel.BUILD_DIR / "_unit_tmp"
        if tmp.exists():
            shutil.rmtree(tmp)
        tmp.mkdir(parents=True)
        try:
            def mk(name: str) -> Path:
                d = tmp / name
                d.mkdir()
                shutil.copy2(still_kernel.DLL_PATH, d / still_kernel.DLL_NAME)
                shutil.copy2(still_kernel.MANIFEST_PATH, d / still_kernel.MANIFEST_NAME)
                return d

            # Missing dir / DLL / manifest
            with self.assertRaises(still_kernel.StillKernelError):
                still_kernel._verify_and_load(tmp / "absent")
            d1 = mk("no_dll"); (d1 / still_kernel.DLL_NAME).unlink()
            with self.assertRaises(still_kernel.StillKernelError):
                still_kernel._verify_and_load(d1)
            d2 = mk("no_man"); (d2 / still_kernel.MANIFEST_NAME).unlink()
            with self.assertRaises(still_kernel.StillKernelError):
                still_kernel._verify_and_load(d2)

            # Tampered DLL SHA-256
            d3 = mk("bad_sha")
            raw = bytearray((d3 / still_kernel.DLL_NAME).read_bytes())
            raw[-1] ^= 0xFF
            (d3 / still_kernel.DLL_NAME).write_bytes(bytes(raw))
            with self.assertRaises(still_kernel.StillKernelError):
                still_kernel._verify_and_load(d3)

            # Stale source digest / wrong ABI / wrong pointer bits / bad PE32
            for tag, patch in (
                ("stale_src", {"sources_digest": "0" * 64}),
                ("bad_abi", {"abi_version": 99}),
                ("bad_bits", {"pointer_bits": 32}),
                ("bad_path", {"dll_relpath": "C:/Temp/x.dll"}),
            ):
                dm = mk(tag)
                m = json.loads((dm / still_kernel.MANIFEST_NAME).read_text("utf-8"))
                m.update(patch)
                (dm / still_kernel.MANIFEST_NAME).write_text(json.dumps(m), "utf-8")
                with self.assertRaises(still_kernel.StillKernelError):
                    still_kernel._verify_and_load(dm)

            # 32-bit PE header with matching SHA rejected BEFORE LoadLibrary
            dpe = mk("pe32")
            buf = bytearray(0x200)
            buf[0:2] = b"MZ"
            struct.pack_into("<I", buf, 0x3C, 0x80)
            buf[0x80:0x84] = b"PE\x00\x00"
            struct.pack_into("<HHIIIHH", buf, 0x84, 0x014C, 1, 0, 0, 0, 0xE0, 0x2000)
            struct.pack_into("<H", buf, 0x98, 0x010B)
            (dpe / still_kernel.DLL_NAME).write_bytes(bytes(buf))
            m = json.loads((dpe / still_kernel.MANIFEST_NAME).read_text("utf-8"))
            import hashlib
            m["dll_sha256"] = hashlib.sha256(bytes(buf)).hexdigest()
            m["dll_size"] = len(buf)
            (dpe / still_kernel.MANIFEST_NAME).write_text(json.dumps(m), "utf-8")
            with self.assertRaises(still_kernel.StillKernelError):
                still_kernel._verify_and_load(dpe)
        finally:
            if tmp.exists():
                shutil.rmtree(tmp)

    def test_synthetic_equivalence_vga_and_hd(self):
        print()
        header = (
            f"{'Shape':<8} {'Case':<19} {'L_ref':>10} {'L_new':>10} {'|dL|':>9} "
            f"{'R_ref':>10} {'R_new':>10} {'|dR|':>9} {'<=1.0':>6}"
        )
        print(header)
        print("-" * len(header))

        max_diff = 0.0
        for shape, seed in (((480, 640), 101), ((720, 1280), 202)):
            tag = "VGA" if shape == (480, 640) else "HD"
            for cname, fa, fb in iter_synthetic_cases(shape, seed):
                rl, rr = ref_compare(fa, fb)
                nl, nr = still_kernel.compare(fa, fb)
                dl = abs(rl - nl)
                dr = abs(rr - nr)
                max_diff = max(max_diff, dl, dr)
                dec_ok = ((rl <= 1.0) == (nl <= 1.0)) and ((rr <= 1.0) == (nr <= 1.0))
                print(
                    f"{tag:<8} {cname:<19} {rl:>10.6f} {nl:>10.6f} {dl:>9.2e} "
                    f"{rr:>10.6f} {nr:>10.6f} {dr:>9.2e} {str(dec_ok):>6}"
                )
                self.assertTrue(dec_ok, msg=f"{tag}/{cname}: <=1.0 decision mismatch")
                self.assertEqual(rl, nl, msg=f"{tag}/{cname} left mismatch: {rl} vs {nl}")
                self.assertEqual(rr, nr, msg=f"{tag}/{cname} right mismatch: {rr} vs {nr}")
        print(f"[synthetic] overall max abs diff = {max_diff:.3e}")


def run_timing_comparison():
    rng = np.random.default_rng(20270103)
    print()
    print("Single-threaded AB/BA timing (cv2.setNumThreads(1), OPENBLAS_NUM_THREADS=1):")
    for tag, shape, rounds in (("VGA 480x640", (480, 640), 60), ("HD 720x1280", (720, 1280), 30)):
        h, w = shape
        l1 = rng.integers(20, 235, (h, w), dtype=np.uint8)
        r1 = rng.integers(20, 235, (h, w), dtype=np.uint8)
        l2 = np.clip(l1.astype(np.int16) + rng.integers(-4, 5, (h, w)), 0, 255).astype(np.uint8)
        r2 = np.clip(r1.astype(np.int16) + rng.integers(-4, 5, (h, w)), 0, 255).astype(np.uint8)
        fa = make_frame(l1, r1, rng=rng)
        fb = make_frame(l2, r2, rng=rng)

        for _ in range(5):
            ref_compare(fa, fb)
            still_kernel.compare(fa, fb)

        t_ref, t_new = [], []
        for i in range(rounds):
            if (i & 1) == 0:
                t0 = time.perf_counter(); ref_compare(fa, fb); t1 = time.perf_counter()
                t2 = time.perf_counter(); still_kernel.compare(fa, fb); t3 = time.perf_counter()
            else:
                t2 = time.perf_counter(); still_kernel.compare(fa, fb); t3 = time.perf_counter()
                t0 = time.perf_counter(); ref_compare(fa, fb); t1 = time.perf_counter()
            t_ref.append((t1 - t0) * 1e3)
            t_new.append((t3 - t2) * 1e3)

        rp50, rpk = float(np.median(t_ref)), float(np.max(t_ref))
        np50, npk = float(np.median(t_new)), float(np.max(t_new))
        print(
            f"  {tag:<12}: ref P50={rp50:6.3f}ms (peak={rpk:6.3f}ms) | "
            f"new P50={np50:6.3f}ms (peak={npk:6.3f}ms) | speedup={rp50 / np50:5.2f}x"
        )


def main() -> int:
    t0 = time.perf_counter()
    suite = unittest.defaultTestLoader.loadTestsFromModule(sys.modules[__name__])
    runner = unittest.TextTestRunner(verbosity=2)
    result = runner.run(suite)
    if result.wasSuccessful():
        run_timing_comparison()
    elapsed = time.perf_counter() - t0
    rss = peak_rss_mib()
    print(f"\n[test_still_kernel] elapsed={elapsed:.2f}s, peak_rss={rss:.1f} MiB (<{MAX_MEM_MIB:.0f} MiB)")
    if rss >= MAX_MEM_MIB:
        print(f"[test_still_kernel] FAIL: peak RSS {rss:.1f} MiB >= {MAX_MEM_MIB} MiB", file=sys.stderr)
        return 1
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    raise SystemExit(main())
