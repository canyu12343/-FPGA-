#!/usr/bin/env python3
"""Single-threaded AB/BA interleaved benchmark & bitwise audit for V21 floor_kernel.

Usage (from repository root D:\\FPGA):
    python -B -X utf8 verification/v21_verify/floor_kernel/bench_floor_kernel.py
"""
from __future__ import annotations

import ctypes
import os
import sys
import time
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

MAX_MEM_MIB = 300.0
MAX_TIME_SEC = 120.0
SEED = 20270103


def ref_score(
    r: np.ndarray,
    pv: np.ndarray,
    cols: np.ndarray,
    errs: np.ndarray,
    wt: np.ndarray,
) -> np.ndarray:
    """Verbatim reference from software/host_pc/geometry_v11/v19/support_cold_fast.py.

    Preserves the entire reference flow and allocations.
    """
    tile = r @ pv.T.astype("f")
    tile -= cols
    tile /= errs
    tile *= tile
    np.subtract(1.0, tile, out=tile)
    np.maximum(0.0, tile, out=tile)
    return tile.T @ wt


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


def make_inputs(rng: np.random.Generator, n_rows: int, k_cols: int):
    r = np.empty((n_rows, 3), dtype=np.float32)
    r[:, 0] = rng.uniform(-0.8, 0.8, size=n_rows).astype(np.float32)
    r[:, 1] = rng.uniform(-0.6, 0.6, size=n_rows).astype(np.float32)
    r[:, 2] = 1.0
    true_plane = np.array([0.05, 18.5, 12.0], dtype=np.float64)
    d = np.clip(r.astype(np.float64) @ true_plane + rng.normal(0.0, 0.35, size=n_rows), 2.0, 90.0)
    cols = d[:, None].astype(np.float32)
    errs = np.clip(0.013 * d, 0.12, 0.50)[:, None].astype(np.float32)
    wt = rng.choice(np.array([0.65, 0.85, 1.25, 1.45], dtype=np.float32), size=n_rows)
    pv = np.empty((k_cols, 3), dtype=np.float64)
    pv[:, 0] = true_plane[0] + rng.normal(0.0, 0.4, size=k_cols)
    pv[:, 1] = true_plane[1] + rng.normal(0.0, 1.2, size=k_cols)
    pv[:, 2] = true_plane[2] + rng.normal(0.0, 1.2, size=k_cols)
    return r, pv, cols, errs, wt


def run_ab_ba(score_fn, r, pv, cols, errs, wt, rounds: int):
    # Warmup both paths equally.
    for _ in range(8):
        ref_score(r, pv, cols, errs, wt)
        score_fn(r, pv, cols, errs, wt)

    ref_us: list[float] = []
    new_us: list[float] = []
    all_bitwise = True
    max_abs = 0.0
    winner_exact = True

    for i in range(rounds):
        if (i & 1) == 0:
            # AB
            t0 = time.perf_counter()
            a = ref_score(r, pv, cols, errs, wt)
            t1 = time.perf_counter()
            t2 = time.perf_counter()
            b = score_fn(r, pv, cols, errs, wt)
            t3 = time.perf_counter()
        else:
            # BA
            t2 = time.perf_counter()
            b = score_fn(r, pv, cols, errs, wt)
            t3 = time.perf_counter()
            t0 = time.perf_counter()
            a = ref_score(r, pv, cols, errs, wt)
            t1 = time.perf_counter()

        ref_us.append((t1 - t0) * 1e6)
        new_us.append((t3 - t2) * 1e6)

        if not np.array_equal(a.view(np.uint32), b.view(np.uint32)):
            all_bitwise = False
        diff = float(np.max(np.abs(a - b)))
        if diff > max_abs:
            max_abs = diff
        if int(a.argmax()) != int(b.argmax()):
            winner_exact = False

    ref_arr = np.array(ref_us, dtype=np.float64)
    new_arr = np.array(new_us, dtype=np.float64)
    return {
        "bitwise": all_bitwise,
        "max_abs": max_abs,
        "winner_exact": winner_exact,
        "ref_p50": float(np.median(ref_arr)),
        "ref_peak": float(np.max(ref_arr)),
        "new_p50": float(np.median(new_arr)),
        "new_peak": float(np.max(new_arr)),
        "speedup_p50": float(np.median(ref_arr) / np.median(new_arr)),
    }


def run_sweep_ab_ba(score_fn, rng: np.random.Generator, n_rows: int, n_cand: int, rounds: int):
    """Benchmark full support.seed()-style 192-wide candidate sweep."""
    r, norm, cols, errs, wt = make_inputs(rng, n_rows, n_cand)

    def sweep_ref():
        best = -1.0
        win = -1
        for start in range(0, n_cand, 192):
            pv = norm[start : start + 192]
            merit = ref_score(r, pv, cols, errs, wt)
            peak = int(merit.argmax())
            if merit[peak] > best:
                best = float(merit[peak])
                win = start + peak
        return best, win

    def sweep_new():
        best = -1.0
        win = -1
        for start in range(0, n_cand, 192):
            pv = norm[start : start + 192]
            merit = score_fn(r, pv, cols, errs, wt)
            peak = int(merit.argmax())
            if merit[peak] > best:
                best = float(merit[peak])
                win = start + peak
        return best, win

    for _ in range(3):
        sweep_ref()
        sweep_new()

    ref_ms: list[float] = []
    new_ms: list[float] = []
    exact = True
    for i in range(rounds):
        if (i & 1) == 0:
            t0 = time.perf_counter(); ar = sweep_ref(); t1 = time.perf_counter()
            t2 = time.perf_counter(); br = sweep_new(); t3 = time.perf_counter()
        else:
            t2 = time.perf_counter(); br = sweep_new(); t3 = time.perf_counter()
            t0 = time.perf_counter(); ar = sweep_ref(); t1 = time.perf_counter()
        ref_ms.append((t1 - t0) * 1e3)
        new_ms.append((t3 - t2) * 1e3)
        if ar != br:
            exact = False

    return {
        "exact": exact,
        "ref_p50_ms": float(np.median(ref_ms)),
        "ref_peak_ms": float(np.max(ref_ms)),
        "new_p50_ms": float(np.median(new_ms)),
        "new_peak_ms": float(np.max(new_ms)),
        "speedup_p50": float(np.median(ref_ms) / np.median(new_ms)),
    }


def main() -> int:
    t_start = time.perf_counter()
    score_fn = floor_kernel.prepare()
    print(f"[bench] dll={score_fn.dll_path}")
    print(f"[bench] abi={score_fn.abi_version}, simd_flags=0x{score_fn.simd_flags:x}, sha256={score_fn.dll_sha256[:16]}...")
    print(f"[bench] single-thread env: OPENBLAS_NUM_THREADS={os.environ['OPENBLAS_NUM_THREADS']}, seed={SEED}")
    print()

    rng = np.random.default_rng(SEED)
    header = (
        f"{'Case':<16} {'Bitwise':<8} {'MaxDiff':<9} {'WinEq':<6} "
        f"{'Ref P50(us)':>11} {'Ref Peak(us)':>12} {'New P50(us)':>11} {'New Peak(us)':>12} {'Speedup':>8}"
    )
    print(header)
    print("-" * len(header))

    all_ok = True
    for label, n_rows in (("VGA", 2160), ("HD", 6420)):
        for k_cols in (1, 7, 191, 192):
            r, pv, cols, errs, wt = make_inputs(rng, n_rows, k_cols)
            rounds = 80 if k_cols >= 191 else 200
            res = run_ab_ba(score_fn, r, pv, cols, errs, wt, rounds)
            all_ok = all_ok and res["bitwise"] and res["winner_exact"] and (res["max_abs"] == 0.0)
            case_str = f"{label} N={n_rows} K={k_cols}"
            print(
                f"{case_str:<16} {str(res['bitwise']):<8} {res['max_abs']:<9.1e} {str(res['winner_exact']):<6} "
                f"{res['ref_p50']:>11.1f} {res['ref_peak']:>12.1f} "
                f"{res['new_p50']:>11.1f} {res['new_peak']:>12.1f} {res['speedup_p50']:>7.2f}x"
            )

    print()
    print("Full 192-chunk candidate sweep (M=2400 candidates = 12x192 + 96 tail, AB/BA):")
    for label, n_rows in (("VGA", 2160), ("HD", 6420)):
        sw = run_sweep_ab_ba(score_fn, rng, n_rows, 2400, rounds=20)
        all_ok = all_ok and sw["exact"]
        print(
            f"  {label:<3} N={n_rows} M=2400: exact={sw['exact']} | "
            f"ref_p50={sw['ref_p50_ms']:.2f}ms (peak={sw['ref_peak_ms']:.2f}ms) | "
            f"new_p50={sw['new_p50_ms']:.2f}ms (peak={sw['new_peak_ms']:.2f}ms) | "
            f"speedup={sw['speedup_p50']:.2f}x"
        )

    elapsed = time.perf_counter() - t_start
    rss = peak_rss_mib()
    print()
    print(f"[bench] elapsed={elapsed:.2f}s (<{MAX_TIME_SEC:.0f}s), peak_rss={rss:.1f} MiB (<{MAX_MEM_MIB:.0f} MiB)")
    if not all_ok:
        print("[bench] FAIL: numerical mismatch detected", file=sys.stderr)
        return 1
    if elapsed >= MAX_TIME_SEC or rss >= MAX_MEM_MIB:
        print("[bench] FAIL: exceeded resource budget", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
