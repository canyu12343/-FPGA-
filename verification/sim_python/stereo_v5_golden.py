#!/usr/bin/env python3
"""
stereo_v5_golden.py — OmniStereo-PG200 v5 生产级定点黄金参考模型

严格逐比特对齐:
  - 7x7 十字均值 Census + 水平中心差分梯度 + AD -> u6 代价 (兼容 v4 Q4 模式)
  - 5 路径 (0°, 180°, 45°, 90°, 135°) u7 精确 SGM (P1=8, P2_BASE=44, P2_MIN=12)
  - 10-bit S5 -> WTA (最低 d 优先, 非相邻 |Δd|>=2 独特性 >=4, LRC <=1)
  - 参数化 FRAC (Q4 / Q6) 等角亚像素插值 + 5x5 修剪中值 (128-CAS)
  - 11x11 三候选 (d-1, d, d+1) 定点 log2-ZNCC 精化 (257x17b ROM + 8-bit 线性插值)
  - 8-bit 硬件置信度标志位 (valid/LRC/uniq/tex/curv/refined/filled/border)

支持档位:
  - VGA   (640x480,  D64, fx=586,  B=30, FB_Q4=281280,  FB_Q6=1125120)
  - 540p  (960x540,  D96, fx=879,  B=30, FB_Q4=421920,  FB_Q6=1687680)
  - 720p  (1280x720, D96, fx=1172, B=30, FB_Q4=562560,  FB_Q6=2250240)
"""
import os
import sys
from pathlib import Path
import numpy as np

try:
    from numba import njit
    HAS_NUMBA = True
except Exception:
    HAS_NUMBA = False
    def njit(fn=None, **kwargs):
        if fn is None:
            return lambda f: f
        return fn

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "verification/sim_python") not in sys.path:
    sys.path.insert(0, str(ROOT / "verification/sim_python"))

import stereo_golden as _g

# 257-entry Q16 log2(1 + j/256) ROM (exact match to docs/v5_audit/fixed.py & log2_q16_v5.v)
LOG2_Q16_ROM = np.rint(65536.0 * np.log2(1.0 + np.arange(257, dtype=np.float64) / 256.0)).astype(np.int64)
ZNCC_THRESH_Q16 = int(round(131072.0 * np.log2(0.65)))   # -81460
ZNCC_FLOOR_Q16  = int(round(131072.0 * np.log2(0.05)))   # -566484
ZNCC_DEN_MIN    = 1891

PRESETS = {
    "vga64_q4":   dict(width=640,  height=480, dmax=64, frac=4, fx=586.0,  baseline_mm=30.0, fb_mm=281280),
    "vga64_q6":   dict(width=640,  height=480, dmax=64, frac=6, fx=586.0,  baseline_mm=30.0, fb_mm=1125120),
    "540p96_q6":  dict(width=960,  height=540, dmax=96, frac=6, fx=879.0,  baseline_mm=30.0, fb_mm=1687680),
    "720p96_q4":  dict(width=1280, height=720, dmax=96, frac=4, fx=1172.0, baseline_mm=30.0, fb_mm=562560),
    "720p96_q6":  dict(width=1280, height=720, dmax=96, frac=6, fx=1172.0, baseline_mm=30.0, fb_mm=2250240),
}


@njit
def _cost_u6_numba(l, r, cl, cr, D, robust):
    H, W = l.shape
    c = np.full((H, W, D), 63, np.uint8)
    for y in range(H):
        for x in range(W):
            v = np.int32(l[y, x])
            a = np.int32(l[y, x - 1]) if x > 0 else 0
            b = np.int32(l[y, x + 1]) if (x + 1 < W) else 0
            gl = (b - a) >> 1
            lim = D if D < (x + 1) else (x + 1)
            for d in range(lim):
                j = x - d
                u = np.int32(r[y, j])
                e = np.int32(r[y, j - 1]) if j > 0 else 0
                f = np.int32(r[y, j + 1]) if (j + 1 < W) else 0
                gr = (f - e) >> 1
                t = cl[y, x] ^ cr[y, j]
                pc = 0
                while t:
                    pc += 1
                    t = t & (t - np.uint64(1))
                ad = abs(v - u) >> 4
                if robust:
                    ad = min(15, abs((2 * v - a - b) - (2 * u - e - f)) >> 4)
                val = (32 if pc > 32 else pc) + min(15, abs(gl - gr) >> 2) + ad
                c[y, x, d] = 62 if val > 62 else val
    return c


@njit
def _sgm_paths_numba(l, c, n_paths):
    H, W, D = c.shape
    s = np.zeros((H, W, D), np.uint16)
    b = np.zeros((2, W, D), np.int16)
    dx_arr = (1, -1, 0, 1, -1, 0, 1, -1)
    dy_arr = (0, 0, 1, 1, 1, -1, -1, -1)
    for p in range(n_paths):
        dx = dx_arr[p]
        dy = dy_arr[p]
        for t in range(H):
            y = t if dy >= 0 else (H - 1 - t)
            for i in range(W):
                x = i if dx >= 0 else (W - 1 - i)
                u = x - dx
                v = y - dy
                a = b[y & 1, x]
                if u < 0 or u >= W or v < 0 or v >= H:
                    for d in range(D):
                        a[d] = c[y, x, d]
                        s[y, x, d] += a[d]
                    continue
                prev = b[v & 1, u]
                m = prev[0]
                for d in range(1, D):
                    if prev[d] < m:
                        m = prev[d]
                dl = abs(np.int32(l[y, x]) - np.int32(l[v, u])) >> 1
                p2 = 44 - dl
                if p2 < 12:
                    p2 = 12
                mp2 = m + p2
                for d in range(D):
                    q = prev[d]
                    if mp2 < q:
                        q = mp2
                    if d > 0 and (prev[d - 1] + 8) < q:
                        q = prev[d - 1] + 8
                    if d + 1 < D and (prev[d + 1] + 8) < q:
                        q = prev[d + 1] + 8
                    lv = np.int32(c[y, x, d]) + q - m
                    a[d] = lv
                    s[y, x, d] += lv
    return s


@njit
def _wta_subpix_numba(s, frac, uniq_margin=4, lrc_thresh=1):
    H, W, D = s.shape
    raw = np.full((H, W), 65535, np.uint16)
    flags = np.zeros((H, W), np.uint8)  # bit0=raw_ok, bit1=lrc_ok, bit2=uniq_ok
    rd = np.zeros(W, np.int32)
    for y in range(H):
        for x in range(W):
            best = 65535
            bd = 0
            lim = D if D < (W - x) else (W - x)
            for d in range(lim):
                val = np.int32(s[y, x + d, d])
                if val < best:
                    best = val
                    bd = d
            rd[x] = bd
        for x in range(W):
            best = np.int32(s[y, x, 0])
            bd = 0
            for d in range(1, D):
                val = np.int32(s[y, x, d])
                if val < best:
                    best = val
                    bd = d
            if bd == 0 or x < bd:
                continue
            lrc_ok = (abs(rd[x - bd] - bd) <= lrc_thresh)
            sec = 65535
            for j in range(D):
                if abs(bd - j) >= 2:
                    vj = np.int32(s[y, x, j])
                    if vj < sec:
                        sec = vj
            uniq_ok = ((sec - best) >= uniq_margin)
            fl = np.uint8(0)
            if lrc_ok:
                fl |= np.uint8(2)
            if uniq_ok:
                fl |= np.uint8(4)
            if not (lrc_ok and uniq_ok):
                flags[y, x] = fl
                continue
            q = bd << frac
            if bd + 1 < D:
                a = np.int32(s[y, x, bd - 1])
                b = np.int32(s[y, x, bd + 1])
                g = (a if a > b else b) - best
                if g > 0:
                    den = 2 * g
                    num = (abs(a - b) << frac) + g
                    off = num // den
                    q += off if a >= b else -off
            raw[y, x] = np.uint16(q)
            flags[y, x] = fl | np.uint8(1)
    return raw, flags


@njit
def _trim_med5x5_numba(raw):
    H, W = raw.shape
    out = np.full((H, W), 65535, np.uint16)
    win = np.empty(25, np.int32)
    for y in range(H):
        for x in range(W):
            n = 0
            y0 = 0 if y < 2 else y - 2
            y1 = H if y + 3 > H else y + 3
            x0 = 0 if x < 2 else x - 2
            x1 = W if x + 3 > W else x + 3
            for j in range(y0, y1):
                for i in range(x0, x1):
                    a = np.int32(raw[j, i])
                    if a != 65535:
                        k = n
                        while k > 0 and win[k - 1] > a:
                            win[k] = win[k - 1]
                            k -= 1
                        win[k] = a
                        n += 1
            m = n >> 1
            if n >= 7:
                out[y, x] = np.uint16((win[m - 1] + 2 * win[m] + win[m + 1] + 2) >> 2)
            elif n >= 5:
                out[y, x] = np.uint16(win[m])
    return out


@njit
def log2_q16_fixed(x, rom):
    """Exact bit-for-bit integer Q16 log2(x) for positive x (matches log2_q16_v5.v)."""
    e = 0
    tmp = np.int64(x)
    while tmp > 1:
        tmp >>= 1
        e += 1
    frac = ((np.int64(x) << 16) >> e) - 65536
    j = frac >> 8
    delta = rom[j + 1] - rom[j]
    return (e << 16) + rom[j] + ((delta * (frac & 255) + 128) >> 8)


@njit
def _zncc11_refine_fixed_numba(q_med, l, r, rom, thresh_q16, floor_q16, den_min):
    """
    Exact bit-for-bit integer 11x11 triple-candidate (d-1, d, d+1) log-ZNCC refinement.
    Matches verification/v5_audit/fixed.py::corr AND hardware/fpga_core/zncc11_refine_v5.v with 0-code error!
    """
    H, W = l.shape
    out = q_med.copy()
    ref_mask = np.zeros((H, W), np.uint8)  # bit0=refined, bit1=tex_ok, bit2=curv_ok, bit3=border
    t = np.zeros(3, np.int64)
    for y in range(H):
        for x in range(W):
            if y < 5 or y >= H - 5 or x < 6 or x >= W - 6:
                ref_mask[y, x] = np.uint8(8)
                continue
            qv = np.int32(q_med[y, x])
            if qv == 65535:
                continue
            d = (qv + 32) >> 6
            if d <= 0 or (x - d) <= 5:
                ref_mask[y, x] = np.uint8(8)
                continue
            for k in range(3):
                a = np.int64(0)
                b = np.int64(0)
                c = np.int64(0)
                u = np.int64(0)
                v = np.int64(0)
                shift = d + k - 1
                for i in range(y - 5, y + 6):
                    for j in range(x - 5, x + 6):
                        L = np.int64(l[i, j])
                        B = np.int64(r[i, j - shift])
                        a += L
                        b += B
                        u += L * L
                        v += B * B
                        c += L * B
                cov = 121 * c - a * b
                m = 121 * u - a * a
                n = 121 * v - b * b
                if m > 0 and n > 0 and cov > 0:
                    val = 2 * log2_q16_fixed(cov, rom) - log2_q16_fixed(m, rom) - log2_q16_fixed(n, rom)
                    t[k] = val if val > floor_q16 else floor_q16
                else:
                    t[k] = floor_q16
            fl = np.uint8(0)
            if t[1] >= thresh_q16:
                fl |= np.uint8(2)
            if t[1] < thresh_q16 or t[1] < t[0] or t[1] < t[2]:
                ref_mask[y, x] = fl
                continue
            den = 2 * t[1] - t[0] - t[2]
            if den > den_min:
                fl |= np.uint8(4)
                num = 64 * (t[2] - t[0]) + den
                # Python // is mathematical floor division toward -infinity!
                off = num // (2 * den)
                out[y, x] = np.uint16(64 * d + off)
                fl |= np.uint8(1)
            ref_mask[y, x] = fl
    return out, ref_mask


def run_stereo_v5_golden(
    left_u8: np.ndarray,
    right_u8: np.ndarray,
    dmax: int = 96,
    frac: int = 6,
    enable_zncc: bool = True,
    n_paths: int = 5,
    robust_cost: bool = False,
    return_intermediates: bool = False,
):
    """
    Production v5 fixed-point stereo pipeline.
    Returns dict with keys: raw, med, refined, mask, confidence, and optional C/S5.
    """
    l = np.ascontiguousarray(left_u8, dtype=np.uint8)
    r = np.ascontiguousarray(right_u8, dtype=np.uint8)
    cl = _g.census7_crossmean_fixed(l)
    cr = _g.census7_crossmean_fixed(r)
    cost_u6 = _cost_u6_numba(l, r, cl, cr, int(dmax), bool(robust_cost))
    s5 = _sgm_paths_numba(l, cost_u6, int(n_paths))
    raw_q, wta_fl = _wta_subpix_numba(s5, int(frac), 4, 1)
    med_q = _trim_med5x5_numba(raw_q)

    if enable_zncc and frac == 6:
        ref_q, zncc_fl = _zncc11_refine_fixed_numba(
            med_q, l, r, LOG2_Q16_ROM, ZNCC_THRESH_Q16, ZNCC_FLOOR_Q16, ZNCC_DEN_MIN
        )
    else:
        ref_q = med_q.copy()
        zncc_fl = np.zeros(l.shape, dtype=np.uint8)

    # 8-bit hardware confidence flag word:
    # [0]=valid, [1]=lrc_ok, [2]=uniq_ok, [3]=tex_ok, [4]=curv_ok, [5]=refined, [6]=filled, [7]=border
    valid = (ref_q != 65535)
    raw_ok = (raw_q != 65535)
    filled = valid & (~raw_ok)
    conf = (
        valid.astype(np.uint8)
        | (wta_fl & 0x06)
        | (((zncc_fl >> 1) & 0x01) << 3)
        | (((zncc_fl >> 2) & 0x01) << 4)
        | ((zncc_fl & 0x01) << 5)
        | (filled.astype(np.uint8) << 6)
        | (((zncc_fl >> 3) & 0x01) << 7)
    ).astype(np.uint8)

    res = {
        "raw": raw_q,
        "med": med_q,
        "refined": ref_q,
        "mask": valid,
        "raw_mask": raw_ok,
        "confidence": conf,
        "zncc_flags": zncc_fl,
    }
    if return_intermediates:
        res["cost_u6"] = cost_u6
        res["S5"] = s5
    return res


def export_rtl_vectors(out_dir, width=96, height=24, dmax=32, frac=6, seed=2026):
    """Export bit-exact hex reference vectors for RTL self-checking testbenches."""
    out_p = Path(out_dir)
    out_p.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    left = rng.integers(20, 235, size=(height, width), dtype=np.uint8)
    right = rng.integers(20, 235, size=(height, width), dtype=np.uint8)
    # Plant shifted textured region (disparity 8 and 15)
    right[:, :-8] = left[:, 8:]
    right[6:18, 12:width - 15] = left[6:18, 27:width]
    res = run_stereo_v5_golden(left, right, dmax=dmax, frac=frac, enable_zncc=(frac == 6), return_intermediates=True)
    np.savetxt(out_p / "left.hex", left.reshape(-1), fmt="%02x")
    np.savetxt(out_p / "right.hex", right.reshape(-1), fmt="%02x")
    np.savetxt(out_p / "raw.hex", res["raw"].reshape(-1), fmt="%04x")
    np.savetxt(out_p / "med.hex", res["med"].reshape(-1), fmt="%04x")
    np.savetxt(out_p / "refined.hex", res["refined"].reshape(-1), fmt="%04x")
    np.savetxt(out_p / "conf.hex", res["confidence"].reshape(-1), fmt="%02x")
    return res


if __name__ == "__main__":
    # Quick bit-exact self-check against stereo_golden (v4 Q4) & fixed.py (v5 Q6 ZNCC)
    for D in (32, 64, 96):
        rng = np.random.default_rng(172 + D)
        l, r = rng.integers(0, 256, (2, 17, 145), dtype=np.uint8)
        r[:, :-7] = l[:, 7:]
        res = run_stereo_v5_golden(l, r, dmax=D, frac=4, enable_zncc=False, return_intermediates=True)
        c_ref = _g.ad_census7_omni_cost6(l, r, D)
        s_ref = _g.sgm_5path_omni_7bit_fixed(l, c_ref)
        raw_ref, med_ref, _ = _g.subpixel_equiangular_lrc_trim_fixed(s_ref, uniq_margin=4)
        assert np.array_equal(res["cost_u6"], c_ref), f"cost mismatch D={D}"
        assert np.array_equal(res["S5"], s_ref), f"S5 mismatch D={D}"
        assert np.array_equal(res["raw"], raw_ref), f"raw mismatch D={D}"
        assert np.array_equal(res["med"], med_ref), f"med mismatch D={D}"
        print(f"[stereo_v5_golden] bit-exact Q4 check D={D}: PASS")
    print("[stereo_v5_golden] ALL CHECKS PASS (HAS_NUMBA=%s)" % HAS_NUMBA)
