#!/usr/bin/env python3
"""Self-check and timing benchmark for OmniStereo V21 low-memory scanline stereo engine.

Usage (from repository root D:\\FPGA):
    python -B -X utf8 verification/v21_verify/scanline/test_scanline.py
"""
from __future__ import annotations

import gc
import hashlib
import os
import sys
import time
from pathlib import Path

# NUMBA_DISABLE_JIT alone still imports the optional native extension.
# Use the golden model's own pure Python route even if the host has a
# NumPy 1.x Numba binary and a NumPy 2.x user installation.
os.environ["NUMBA_DISABLE_JIT"] = "1"
for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ[key] = "1"

_THIS_DIR = Path(__file__).resolve().parent
_REPO_ROOT = _THIS_DIR.parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))
_SIM_PY = _REPO_ROOT / "verification" / "sim_python"
if str(_SIM_PY) not in sys.path:
    sys.path.insert(0, str(_SIM_PY))

import numpy as np  # noqa: E402
_previous = sys.modules.get("numba")
sys.modules["numba"] = None
try:
    import stereo_v6_golden as v6_golden
finally:
    if _previous is None:
        del sys.modules["numba"]
    else:
        sys.modules["numba"] = _previous
if v6_golden.HAS_NUMBA:
    raise RuntimeError("Run this test in a fresh Python process without JIT")

from verification.v21_verify.scanline import INVALID_Q, match, verify_build_integrity  # noqa: E402
from verification.v21_verify.scanline._paths import (  # noqa: E402
    enforce_min_ram,
    process_current_rss_mib,
    process_peak_rss_mib,
    set_low_priority,
)

EXPECTED_KEYS = ("raw_q", "med_q", "sgm_conf", "ref_q", "ref_conf", "refined", "rect_inv")
EXPECTED_DTYPES = {
    "raw_q": np.uint16,
    "med_q": np.uint16,
    "sgm_conf": np.uint8,
    "ref_q": np.uint16,
    "ref_conf": np.uint8,
    "refined": np.uint8,
    "rect_inv": np.uint8,
}


def _arr_hash(arr: np.ndarray | None) -> str | None:
    if arr is None:
        return None
    return hashlib.sha256(np.ascontiguousarray(arr).tobytes()).hexdigest()


def _make_textured_pair(
    H: int,
    W: int,
    dmax: int,
    seed: int,
    disp_bg: int,
    disp_fg: int,
    fg_box: tuple[int, int, int, int] | None = None,
    subpix_shift: bool = False,
) -> tuple[np.ndarray, np.ndarray]:
    """Synthesize band-limited textured stereo pair with low memory footprint."""
    rng = np.random.default_rng(seed)
    pad = max(dmax, disp_bg, disp_fg) + 4
    base = rng.integers(24, 232, size=(H, W + pad), dtype=np.uint8)
    # 2-tap horizontal smoothing so 11x11 ZNCC exhibits smooth correlation peaks
    tex = ((base[:, :-1].astype(np.uint16) + base[:, 1:].astype(np.uint16)) >> 1).astype(np.uint8)

    R = tex[:, :W].copy()
    L = np.empty((H, W), dtype=np.uint8)

    # Background disparity (optionally 0.5 px subpixel via 2-tap average)
    if disp_bg == 0:
        L[:, :] = R[:, :]
    elif disp_bg < W:
        L[:, :disp_bg] = rng.integers(20, 230, size=(H, disp_bg), dtype=np.uint8)
        if subpix_shift and disp_bg + 1 < W:
            L[:, disp_bg:] = (
                (R[:, : W - disp_bg].astype(np.uint16) + R[:, 1 : W - disp_bg + 1].astype(np.uint16)) >> 1
            ).astype(np.uint8)
        else:
            L[:, disp_bg:] = R[:, : W - disp_bg]
    else:
        L[:, :] = rng.integers(20, 230, size=(H, W), dtype=np.uint8)

    if fg_box is not None and disp_fg < W:
        y0, y1, x0, x1 = fg_box
        y0 = max(0, min(H, y0))
        y1 = max(y0, min(H, y1))
        x0 = max(disp_fg, min(W, x0))
        x1 = max(x0, min(W, x1))
        if y1 > y0 and x1 > x0:
            if subpix_shift and (x0 - disp_fg - 1) >= 0:
                a = R[y0:y1, x0 - disp_fg : x1 - disp_fg].astype(np.uint16)
                b = R[y0:y1, x0 - disp_fg - 1 : x1 - disp_fg - 1].astype(np.uint16)
                L[y0:y1, x0:x1] = ((3 * a + b + 2) >> 2).astype(np.uint8)
            else:
                L[y0:y1, x0:x1] = R[y0:y1, x0 - disp_fg : x1 - disp_fg]

    return L, R


def _compare_case(
    name: str,
    left: np.ndarray,
    right: np.ndarray,
    *,
    dmax: int,
    ok_l: np.ndarray | None = None,
    ok_r: np.ndarray | None = None,
    require_refined: bool = False,
    require_rect_inv: bool = False,
) -> dict[str, int]:
    h_l_before = _arr_hash(left)
    h_r_before = _arr_hash(right)
    h_ol_before = _arr_hash(ok_l)
    h_or_before = _arr_hash(ok_r)

    t0 = time.perf_counter()
    got = match(left, right, dmax=dmax, ok_l=ok_l, ok_r=ok_r)
    dt_cpp = (time.perf_counter() - t0) * 1000.0

    # Verify caller inputs were never modified
    assert _arr_hash(left) == h_l_before, f"[{name}] left modified!"
    assert _arr_hash(right) == h_r_before, f"[{name}] right modified!"
    assert _arr_hash(ok_l) == h_ol_before, f"[{name}] ok_l modified!"
    assert _arr_hash(ok_r) == h_or_before, f"[{name}] ok_r modified!"

    # Verify exact key set, shapes, and dtypes
    assert set(got.keys()) == set(EXPECTED_KEYS), f"[{name}] key mismatch: {got.keys()}"
    for k in EXPECTED_KEYS:
        assert got[k].shape == left.shape, f"[{name}] {k} shape {got[k].shape} != {left.shape}"
        assert got[k].dtype == EXPECTED_DTYPES[k], f"[{name}] {k} dtype {got[k].dtype} != {EXPECTED_DTYPES[k]}"

    t1 = time.perf_counter()
    ref = v6_golden.run_stereo_v6(
        left,
        right,
        dmax=dmax,
        frac=6,
        ok_l=ok_l,
        ok_r=ok_r,
        strict_mask=True,
        strict_c63=True,
        use_zncc=True,
        uniq_margin=4,
        lrc_thresh=1,
    )
    dt_py = (time.perf_counter() - t1) * 1000.0

    for k in EXPECTED_KEYS:
        assert got[k].dtype == ref[k].dtype, f"[{name}] {k} dtype mismatch vs golden: {got[k].dtype} vs {ref[k].dtype}"
        if not np.array_equal(got[k], ref[k]):
            diff_pos = np.argwhere(got[k] != ref[k])
            y, x = int(diff_pos[0, 0]), int(diff_pos[0, 1])
            raise AssertionError(
                f"[{name}] mismatch in '{k}': {len(diff_pos)} pixels differ; "
                f"first at (y={y}, x={x}): got={got[k][y, x]} ref={ref[k][y, x]}"
            )

    n_valid = int(np.sum(got["ref_q"] != INVALID_Q))
    n_refined = int(np.sum(got["refined"] != 0))
    n_rect_inv = int(np.sum(got["rect_inv"] != 0))
    if require_refined:
        assert n_refined > 0, f"[{name}] expected refined > 0, got 0"
    if require_rect_inv:
        assert n_rect_inv > 0, f"[{name}] expected rect_inv > 0, got 0"

    print(
        f"[PASS] {name:32s} shape={left.shape[0]:3d}x{left.shape[1]:3d} D={dmax:2d} "
        f"valid={n_valid:5d} refined={n_refined:4d} rect_inv={n_rect_inv:4d} "
        f"cpp={dt_cpp:6.2f}ms py={dt_py:7.1f}ms"
    )
    return {"valid": n_valid, "refined": n_refined, "rect_inv": n_rect_inv}


def _test_api_validation() -> None:
    manifest = verify_build_integrity()
    assert "dll_sha256" in manifest and "sources_digest" in manifest

    # Non-contiguous sliced inputs must work and stay unmodified
    base_l, base_r = _make_textured_pair(24, 68, 32, seed=77, disp_bg=5, disp_fg=12, fg_box=(4, 20, 20, 56))
    view_l = base_l[:, ::2]
    view_r = base_r[:, ::2]
    assert not view_l.flags["C_CONTIGUOUS"]
    _compare_case("non_contiguous_slice", view_l, view_r, dmax=32)

    # Error handling checks
    img = np.zeros((16, 16), dtype=np.uint8)
    bad_calls = [
        (lambda: match(img.astype(np.float32), img, dmax=32), ValueError),
        (lambda: match(img, img[:12, :], dmax=32), ValueError),
        (lambda: match(img[None, :, :], img[None, :, :], dmax=32), ValueError),
        (lambda: match(img, img, dmax=0), ValueError),
        (lambda: match(img, img, dmax=256), ValueError),
        (lambda: match(img, img, dmax=True), TypeError),
        (lambda: match(img, img, dmax=32, ok_l=np.ones((16, 15), dtype=np.uint8)), ValueError),
        (lambda: match(img, img, dmax=32, ok_r=np.ones((16, 16), dtype=np.float32)), ValueError),
    ]
    for idx, (fn, exc_type) in enumerate(bad_calls):
        try:
            fn()
        except exc_type:
            continue
        raise AssertionError(f"Expected {exc_type.__name__} on validation check #{idx}")
    print("[PASS] api_validation_and_integrity")


def _run_bit_exact_suite() -> None:
    total_refined = 0

    # 1) D=32 textured scene with subpixel shift & guaranteed ZNCC refinement
    l1, r1 = _make_textured_pair(24, 64, 32, seed=101, disp_bg=4, disp_fg=12, fg_box=(6, 18, 20, 46), subpix_shift=True)
    st = _compare_case("textured_d32_subpix", l1, r1, dmax=32, require_refined=True)
    total_refined += st["refined"]

    # 2) Representative 144x30 D=96 scene with large foreground disparity & ZNCC refinement
    l2, r2 = _make_textured_pair(30, 144, 96, seed=202, disp_bg=14, disp_fg=68, fg_box=(5, 25, 80, 134), subpix_shift=True)
    st = _compare_case("representative_144x30_d96", l2, r2, dmax=96, require_refined=True)
    total_refined += st["refined"]

    # 3) Single-eye invalid masks (ok_l only, ok_r only, both) + bool + non-0/1 values + rect_inv
    l3, r3 = _make_textured_pair(28, 72, 32, seed=303, disp_bg=6, disp_fg=14, fg_box=(5, 23, 24, 60), subpix_shift=True)
    ok_l_only = np.full((28, 72), 255, dtype=np.uint8)
    ok_l_only[0:2, :] = 0
    ok_l_only[10:13, 30:33] = 0
    _compare_case("single_eye_ok_l_only", l3, r3, dmax=32, ok_l=ok_l_only, ok_r=None, require_rect_inv=True)

    ok_r_bool = np.ones((28, 72), dtype=np.bool_)
    ok_r_bool[:, 0:3] = False
    ok_r_bool[12:15, 22:26] = False
    _compare_case("single_eye_ok_r_bool", l3, r3, dmax=32, ok_l=None, ok_r=ok_r_bool, require_rect_inv=True)

    _compare_case("both_eyes_masked", l3, r3, dmax=32, ok_l=ok_l_only, ok_r=ok_r_bool, require_rect_inv=True)

    # 4) Exact ties: flat constant images and periodic patterns
    flat0 = np.zeros((20, 48), dtype=np.uint8)
    _compare_case("ties_all_zero", flat0, flat0, dmax=32)

    flat128 = np.full((20, 48), 128, dtype=np.uint8)
    _compare_case("ties_const_128", flat128, flat128, dmax=32)

    # Periodic horizontal pattern of period 8 -> exact ties across d = 0, 8, 16, 24
    x_idx = np.arange(48, dtype=np.uint8)[None, :]
    y_idx = np.arange(20, dtype=np.uint8)[:, None]
    per_l = (((x_idx % 8) * 31 + (y_idx % 5) * 19) & 0xFF).astype(np.uint8)
    per_r = np.roll(per_l, shift=-3, axis=1)
    _compare_case("ties_periodic_p8", per_l, per_r, dmax=32)

    # 5) Extreme boundary dimensions & D > W
    for (h, w, dmax, seed) in [
        (1, 1, 32, 401),
        (5, 7, 32, 402),
        (11, 11, 32, 403),
        (11, 13, 32, 404),
        (15, 32, 96, 405),  # D > W!
    ]:
        rng = np.random.default_rng(seed)
        lb = rng.integers(0, 256, size=(h, w), dtype=np.uint8)
        rb = rng.integers(0, 256, size=(h, w), dtype=np.uint8)
        _compare_case(f"boundary_{h}x{w}_d{dmax}", lb, rb, dmax=dmax)

    # 6) Disparity edge values: d=0, d=1, and d=D-1 (31) to exercise subpixel & ZNCC d>=D guards
    l6, r6 = _make_textured_pair(24, 72, 32, seed=505, disp_bg=1, disp_fg=31, fg_box=(5, 19, 38, 66), subpix_shift=False)
    l6[2:8, 8:20] = r6[2:8, 8:20]  # d = 0 patch
    _compare_case("disp_bounds_d0_d1_d31", l6, r6, dmax=32)

    assert total_refined > 0, "Expected at least one refined pixel across bit-exact suite"


def _run_fullsize_timing() -> None:
    """Run strictly 1x VGA and 1x 720p timing with scanline C++ ONLY (never golden Python)."""
    for label, H, W, dmax, limit_s, seed in [
        ("VGA_640x480_D96", 480, 640, 96, 1.0, 901),
        ("HD720p_1280x720_D96", 720, 1280, 96, 2.0, 902),
    ]:
        gc.collect()
        enforce_min_ram()
        L, R = _make_textured_pair(
            H, W, dmax, seed=seed, disp_bg=16, disp_fg=64,
            fg_box=(H // 4, (3 * H) // 4, W // 3, (3 * W) // 4),
            subpix_shift=True,
        )
        t0 = time.perf_counter()
        out = match(L, R, dmax=dmax)
        elapsed = time.perf_counter() - t0

        n_valid = int(np.sum(out["ref_q"] != INVALID_Q))
        n_refined = int(np.sum(out["refined"] != 0))
        cur_rss = process_current_rss_mib()
        peak_rss = process_peak_rss_mib()
        print(
            f"[BENCH] {label:20s} time={elapsed * 1000.0:7.2f}ms (target<{limit_s*1000:.0f}ms) "
            f"valid={n_valid}/{H*W} refined={n_refined} "
            f"rss={cur_rss:.1f}MiB peak={peak_rss:.1f}MiB"
        )
        del out, L, R
        gc.collect()
        assert elapsed < limit_s, f"{label} took {elapsed:.3f}s >= target {limit_s:.3f}s"
        assert peak_rss < 290.0, f"Peak RSS {peak_rss:.1f} MiB >= 290 MiB limit"


def main() -> int:
    set_low_priority()
    avail_gib = enforce_min_ram()
    print(f"[env] avail_ram={avail_gib:.2f} GiB NUMBA_DISABLE_JIT={os.environ.get('NUMBA_DISABLE_JIT')}")

    _test_api_validation()
    _run_bit_exact_suite()
    _run_fullsize_timing()

    peak_rss = process_peak_rss_mib()
    print(f"[ALL PASS] peak_rss={peak_rss:.1f} MiB (<290 MiB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
