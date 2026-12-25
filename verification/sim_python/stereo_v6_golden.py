#!/usr/bin/env python3
"""
stereo_v6_golden.py — OmniStereo-PG200 v6 Bit-Exact Fixed-Point Golden Reference Model

Aligns bit-for-bit with the v6 production RTL pipeline:
  1) 7x7 Cross-Mean Census + Central Horizontal Gradient + AD -> u6 cost (0..62 valid, 63 invalid)
     with strict 7x7 source validity propagation (rect_ok_l, rect_ok_r).
  2) 5-path (0°, 180°, 90°, 45°, 135°) u7 exact SGM (P1=8, P2_BASE=44, P2_MIN=12).
  3) STRICT_C63 masked Left WTA, Right Diagonal WTA, Non-Adjacent Uniqueness (|dd|>=2, margin>=4),
     and Subpixel Neighbor Guard (best_d != 255 and neighbors d-1, d+1 valid) with Q4/Q6 interpolation.
  4) LRC (<=1) with separated lrc_match and uniq_ok flags carried into 8-bit hardware confidence.
  5) 5x5 1-2-1 Trimmed Median (valid>=7 -> (a+2b+c+2)>>2; valid>=5 -> b; else 0xFFFF).
  6) 11x11 3-Candidate Fixed-Point log2-ZNCC Refiner with strict 11x11 L + 11x13 R rect_ok mask gate.
"""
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

import stereo_v5_golden as _v5

LOG2_Q16_ROM = _v5.LOG2_Q16_ROM
ZNCC_THRESH_Q16 = _v5.ZNCC_THRESH_Q16
ZNCC_FLOOR_Q16 = _v5.ZNCC_FLOOR_Q16
ZNCC_DEN_MIN = _v5.ZNCC_DEN_MIN
INVALID_Q = 0xFFFF


@njit
def _census7_and_mask(img, ok_mask, strict_mask):
    H, W = img.shape
    cen = np.zeros((H, W), np.uint64)
    win_ok = np.ones((H, W), np.uint8)
    for y in range(H):
        for x in range(W):
            xm1 = np.int32(img[y, x - 1]) if x > 0 else 0
            xp1 = np.int32(img[y, x + 1]) if x + 1 < W else 0
            ym1 = np.int32(img[y - 1, x]) if y > 0 else 0
            yp1 = np.int32(img[y + 1, x]) if y + 1 < H else 0
            c = np.int32(img[y, x])
            ref = (4 * c + ym1 + yp1 + xm1 + xp1 + 4) >> 3
            bits = np.uint64(0)
            w_ok = np.uint8(1 if (not strict_mask or ok_mask[y, x] != 0) else 0)
            bidx = 0
            for dr in range(-3, 4):
                ry = y + dr
                for dc in range(-3, 4):
                    rx = x + dc
                    inb = (0 <= ry < H) and (0 <= rx < W)
                    if strict_mask and inb and ok_mask[ry, rx] == 0:
                        w_ok = np.uint8(0)
                    if not (dr == 0 and dc == 0):
                        p = np.int32(img[ry, rx]) if inb else 0
                        if p < ref:
                            bits |= (np.uint64(1) << np.uint64(bidx))
                        bidx += 1
            cen[y, x] = bits
            win_ok[y, x] = w_ok
    return cen, win_ok


@njit
def _cost_u6_v6(l, r, cl, cr, lok, rok, D, strict_mask):
    H, W = l.shape
    c = np.full((H, W, D), 63, np.uint8)
    for y in range(H):
        for x in range(W):
            v = np.int32(l[y, x])
            a = np.int32(l[y, x - 1]) if x > 0 else 0
            b = np.int32(l[y, x + 1]) if x + 1 < W else 0
            gl = (b - a) >> 1
            lim = D if D < (x + 1) else (x + 1)
            for d in range(lim):
                j = x - d
                if strict_mask and (lok[y, x] == 0 or rok[y, j] == 0):
                    c[y, x, d] = 63
                    continue
                u = np.int32(r[y, j])
                e = np.int32(r[y, j - 1]) if j > 0 else 0
                f = np.int32(r[y, j + 1]) if j + 1 < W else 0
                gr = (f - e) >> 1
                t = cl[y, x] ^ cr[y, j]
                pc = 0
                while t:
                    pc += 1
                    t = t & (t - np.uint64(1))
                ad = abs(v - u) >> 4
                gd = abs(gl - gr) >> 2
                if gd > 15:
                    gd = 15
                val = (32 if pc > 32 else pc) + gd + ad
                c[y, x, d] = 62 if val > 62 else val
    return c


@njit
def _wta_lrc_v6(s5, c, frac, uniq_margin, lrc_thresh, strict_c63):
    H, W, D = s5.shape
    raw_q = np.full((H, W), 65535, np.uint16)
    lrc_m = np.zeros((H, W), np.uint8)
    uniq_m = np.zeros((H, W), np.uint8)
    dmax_q = (D << frac) - 1

    for y in range(H):
        best_d_row = np.full(W, 255, np.uint16)
        disp_q_row = np.full(W, 65535, np.uint16)
        uniq_row = np.zeros(W, np.uint8)
        hasv_row = np.zeros(W, np.uint8)
        r_best_row = np.full(W, 255, np.uint16)

        # Reverse diagonal Right WTA Q[d] = (cost, d)
        rq_c = np.full(D, 1023, np.int32)
        rq_d = np.full(D, 255, np.int32)

        for x in range(W - 1, -1, -1):
            # Left WTA masked by C != 63
            mc = 1023
            bd = 255
            for d in range(D):
                lv = (c[y, x, d] != 63) if strict_c63 else True
                if lv:
                    sc = np.int32(s5[y, x, d])
                    if sc < mc or (sc == mc and d < bd):
                        mc = sc
                        bd = d

            # Right diagonal WTA update (masked by C != 63 and d <= x)
            new_c = np.full(D, 1023, np.int32)
            new_d = np.full(D, 255, np.int32)
            for d in range(D):
                lv = (c[y, x, d] != 63) if strict_c63 else True
                if d <= x and lv:
                    cand_c = np.int32(s5[y, x, d])
                    cand_d = d
                else:
                    cand_c = 1023
                    cand_d = 255
                if x == W - 1 or d == D - 1:
                    prev_c = 1023
                    prev_d = 255
                else:
                    prev_c = rq_c[d + 1]
                    prev_d = rq_d[d + 1]
                if cand_c < prev_c or (cand_c == prev_c and cand_d <= prev_d):
                    new_c[d] = cand_c
                    new_d[d] = cand_d
                else:
                    new_c[d] = prev_c
                    new_d[d] = prev_d
            rq_c = new_c
            rq_d = new_d
            r_best_row[x] = np.uint16(rq_d[0])

            has_v = (bd != 255) and (bd < D)
            hasv_row[x] = 1 if has_v else 0
            best_d_row[x] = np.uint16(bd)

            # Non-adjacent second min (masked by C != 63)
            sec = 1023
            if has_v:
                for d in range(D):
                    lv = (c[y, x, d] != 63) if strict_c63 else True
                    if lv and not (d + 1 >= bd and d <= bd + 1):
                        sc = np.int32(s5[y, x, d])
                        if sc < sec:
                            sec = sc
            if has_v and (uniq_margin == 0 or sec == 1023 or (sec >= mc and (sec - mc) >= uniq_margin)):
                uniq_row[x] = 1
            else:
                uniq_row[x] = 0

            # Subpixel with neighbor validity guard
            if not has_v:
                disp_q_row[x] = 65535
            else:
                nb_ok = True
                if strict_c63 and (0 < bd < D - 1):
                    nb_ok = (c[y, x, bd - 1] != 63) and (c[y, x, bd + 1] != 63)
                if (0 < bd < D - 1) and nb_ok:
                    cm = np.int32(s5[y, x, bd - 1])
                    c0 = np.int32(s5[y, x, bd])
                    cp = np.int32(s5[y, x, bd + 1])
                    cmax = cm if cm >= cp else cp
                    g = (cmax - c0) if cmax >= c0 else 0
                    neg = cm < cp
                    abs_d = (cp - cm) if neg else (cm - cp)
                    if g > 0:
                        rem = (abs_d << (frac - 1)) + (g >> 1)
                        mag = rem // g
                    else:
                        mag = 0
                    dc = (bd << frac) - mag if neg else (bd << frac) + mag
                    if dc < 0:
                        dc = 0
                    elif dc > dmax_q:
                        dc = dmax_q
                    disp_q_row[x] = np.uint16(dc)
                else:
                    disp_q_row[x] = np.uint16(bd << frac)

        # Forward LRC check
        for x in range(W):
            dl = np.int32(best_d_row[x])
            xr = x - dl if (dl != 255 and x >= dl) else 0
            dr = np.int32(r_best_row[xr])
            lrc_ok_px = (
                hasv_row[x] != 0
                and dl != 255
                and dr != 255
                and x >= dl
                and dl > 0
                and abs(dl - dr) <= lrc_thresh
            )
            lrc_m[y, x] = 1 if lrc_ok_px else 0
            uniq_m[y, x] = uniq_row[x]
            if lrc_ok_px and uniq_row[x] != 0:
                raw_q[y, x] = disp_q_row[x]
            else:
                raw_q[y, x] = 65535
    return raw_q, lrc_m, uniq_m


@njit
def _median5_v6(raw_q, lrc_m, uniq_m):
    H, W = raw_q.shape
    med_q = np.full((H, W), 65535, np.uint16)
    conf = np.zeros((H, W), np.uint8)
    buf = np.empty(25, np.int32)
    for y in range(H):
        for x in range(W):
            n = 0
            for dy in range(-2, 3):
                ry = y + dy
                if 0 <= ry < H:
                    for dx in range(-2, 3):
                        rx = x + dx
                        if 0 <= rx < W:
                            v = np.int32(raw_q[ry, rx])
                            if v != 65535:
                                buf[n] = v
                                n += 1
            if n >= 5:
                # Insertion sort
                for i in range(1, n):
                    key = buf[i]
                    j = i - 1
                    while j >= 0 and buf[j] > key:
                        buf[j + 1] = buf[j]
                        j -= 1
                    buf[j + 1] = key
                m = n >> 1
                if n >= 7:
                    med_val = (buf[m - 1] + 2 * buf[m] + buf[m + 1] + 2) >> 2
                else:
                    med_val = buf[m]
                med_q[y, x] = np.uint16(med_val)
            med_ok = 1 if med_q[y, x] != 65535 else 0
            raw_ok = 1 if raw_q[y, x] != 65535 else 0
            filled = 1 if (med_ok == 1 and raw_ok == 0) else 0
            sup_hi = 1 if n >= 13 else 0
            conf[y, x] = np.uint8(
                (sup_hi << 5)
                | (filled << 4)
                | (int(uniq_m[y, x]) << 3)
                | (int(lrc_m[y, x]) << 2)
                | (raw_ok << 1)
                | med_ok
            )
    return med_q, conf


@njit
def _log2_q16(val, rom):
    if val <= 0:
        return np.int64(-1000000000)
    k = 0
    tmp = np.int64(val)
    while tmp >= 2:
        tmp >>= 1
        k += 1
    if k >= 16:
        rem16 = (np.int64(val) >> (k - 16)) & np.int64(0xFFFF)
    else:
        rem16 = (np.int64(val) << (16 - k)) & np.int64(0xFFFF)
    idx = (rem16 >> 8) & np.int64(0xFF)
    frac = rem16 & np.int64(0xFF)
    y0 = rom[idx]
    y1 = rom[idx + 1]
    interp = y0 + (((y1 - y0) * frac + 128) >> 8)
    return (np.int64(k) << 16) + interp


@njit
def _zncc11_v6(l, r, ok_l, ok_r, med_q, conf_in, D, rom, strict_mask):
    H, W = l.shape
    out_q = med_q.copy()
    out_conf = conf_in.copy()
    refined = np.zeros((H, W), np.uint8)
    rect_inv = np.zeros((H, W), np.uint8)

    for y in range(H):
        for x in range(W):
            q = np.int32(med_q[y, x])
            d = (q + 32) >> 6
            border = (
                y < 5 or y >= H - 5 or x < 6 or x >= W - 6
                or (q != 65535 and (d == 0 or x <= d + 5))
            )
            if q == 65535 or border or d >= D:
                out_conf[y, x] = np.uint8(conf_in[y, x] & 0x3F)
                continue

            # Strict 11x11 left + 11x13 right source validity check
            win_ok = True
            if strict_mask:
                for dy in range(-5, 6):
                    for dx in range(-5, 6):
                        if ok_l[y + dy, x + dx] == 0:
                            win_ok = False
                            break
                    if not win_ok:
                        break
                if win_ok:
                    for dy in range(-5, 6):
                        for dx in range(-6, 7):
                            rx = x - d + dx
                            if rx < 0 or rx >= W or ok_r[y + dy, rx] == 0:
                                win_ok = False
                                break
                        if not win_ok:
                            break
            if not win_ok:
                rect_inv[y, x] = 1
                out_conf[y, x] = np.uint8(conf_in[y, x] & 0x3F)
                continue

            sumL = np.int64(0)
            sumL2 = np.int64(0)
            for dy in range(-5, 6):
                for dx in range(-5, 6):
                    lv = np.int64(l[y + dy, x + dx])
                    sumL += lv
                    sumL2 += lv * lv
            vl = 121 * sumL2 - sumL * sumL
            log_vl = _log2_q16(vl, rom) if vl > 0 else np.int64(0)

            T = np.empty(3, np.int64)
            for ki in range(3):
                dk = d - 1 + ki
                sumR = np.int64(0)
                sumR2 = np.int64(0)
                sumLR = np.int64(0)
                for dy in range(-5, 6):
                    for dx in range(-5, 6):
                        lv = np.int64(l[y + dy, x + dx])
                        rv = np.int64(r[y + dy, x - dk + dx])
                        sumR += rv
                        sumR2 += rv * rv
                        sumLR += lv * rv
                vr = 121 * sumR2 - sumR * sumR
                kk = 121 * sumLR - sumL * sumR
                if vl > 0 and vr > 0 and kk > 0:
                    val_t = 2 * _log2_q16(kk, rom) - log_vl - _log2_q16(vr, rom)
                    T[ki] = val_t if val_t > ZNCC_FLOOR_Q16 else np.int64(ZNCC_FLOOR_Q16)
                else:
                    T[ki] = np.int64(ZNCC_FLOOR_Q16)

            tm, t0, tp = T[0], T[1], T[2]
            tex_ok = 1 if t0 >= ZNCC_THRESH_Q16 else 0
            den = 2 * t0 - tm - tp
            do_ref = (t0 >= ZNCC_THRESH_Q16) and (t0 >= tm) and (t0 >= tp) and (den > ZNCC_DEN_MIN)
            if do_ref:
                diff = tp - tm
                if diff >= 0:
                    num = 64 * diff + den
                    mag = num // (2 * den)
                    out_q[y, x] = np.uint16(64 * d + mag)
                else:
                    num = 64 * (-diff) + den - 1
                    mag = num // (2 * den)
                    out_q[y, x] = np.uint16(64 * d - mag)
                refined[y, x] = 1
            out_conf[y, x] = np.uint8(((1 if do_ref else 0) << 7) | (tex_ok << 6) | (conf_in[y, x] & 0x3F))
    return out_q, out_conf, refined, rect_inv


def run_stereo_v6(
    left_u8: np.ndarray,
    right_u8: np.ndarray,
    dmax: int = 96,
    frac: int = 6,
    ok_l: np.ndarray | None = None,
    ok_r: np.ndarray | None = None,
    strict_mask: bool = True,
    strict_c63: bool = True,
    use_zncc: bool = True,
    uniq_margin: int = 4,
    lrc_thresh: int = 1,
) -> dict:
    """Bit-exact v6 production stereo reference model."""
    l = np.ascontiguousarray(left_u8, dtype=np.uint8)
    r = np.ascontiguousarray(right_u8, dtype=np.uint8)
    H, W = l.shape
    ol = np.ones((H, W), np.uint8) if ok_l is None else np.ascontiguousarray(ok_l, dtype=np.uint8)
    or_ = np.ones((H, W), np.uint8) if ok_r is None else np.ascontiguousarray(ok_r, dtype=np.uint8)

    cl, wl_ok = _census7_and_mask(l, ol, strict_mask)
    cr, wr_ok = _census7_and_mask(r, or_, strict_mask)
    cost = _cost_u6_v6(l, r, cl, cr, wl_ok, wr_ok, dmax, strict_mask)
    s5 = _v5._sgm_paths_numba(l, cost, 5)
    raw_q, lrc_m, uniq_m = _wta_lrc_v6(s5, cost, frac, uniq_margin, lrc_thresh, strict_c63)
    med_q, sgm_conf = _median5_v6(raw_q, lrc_m, uniq_m)
    if use_zncc and frac == 6:
        ref_q, ref_conf, refined, rect_inv = _zncc11_v6(
            l, r, ol, or_, med_q, sgm_conf, dmax, LOG2_Q16_ROM, strict_mask
        )
    else:
        ref_q = med_q.copy()
        ref_conf = sgm_conf.copy()
        refined = np.zeros((H, W), np.uint8)
        rect_inv = np.zeros((H, W), np.uint8)
    return {
        "cost": cost,
        "s5": s5,
        "raw_q": raw_q,
        "med_q": med_q,
        "sgm_conf": sgm_conf,
        "ref_q": ref_q,
        "ref_conf": ref_conf,
        "refined": refined,
        "rect_inv": rect_inv,
    }


def export_prod_top_vectors(out_dir: str | Path, width: int = 64, height: int = 24, dmax: int = 32):
    """Export 2 consecutive textured frames with known disparity & invalid mask for tb_prod_join_v6.sv."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    results = []
    for fid, (seed, disp_fg, disp_bg) in enumerate([(101, 12, 4), (202, 8, 2)]):
        rng = np.random.default_rng(seed)
        # Rich band-limited + random texture so 11x11 ZNCC genuinely refines many interior pixels
        base = rng.integers(30, 225, size=(height, width + dmax), dtype=np.int32)
        # Smooth slightly horizontally by 2-tap so subpixel disparity has smooth ZNCC correlation peak
        tex = np.clip((base[:, :-1] + base[:, 1:]) // 2, 16, 240).astype(np.uint8)
        R = tex[:, :width].copy()
        L = np.zeros((height, width), np.uint8)
        for y in range(height):
            for x in range(width):
                in_box = (6 <= y <= 17) and (20 <= x <= 44)
                d = disp_fg if in_box else disp_bg
                xr = x - d
                L[y, x] = R[y, xr] if xr >= 0 else rng.integers(20, 220)
        ok_l = np.ones((height, width), np.uint8)
        ok_r = np.ones((height, width), np.uint8)
        res = run_stereo_v6(L, R, dmax=dmax, frac=6, ok_l=ok_l, ok_r=ok_r, strict_mask=True, strict_c63=True, use_zncc=True)
        for name, arr, fmt in [
            (f"f{fid}_l.hex", L, "{:02x}"),
            (f"f{fid}_r.hex", R, "{:02x}"),
            (f"f{fid}_med.hex", res["med_q"], "{:04x}"),
            (f"f{fid}_ref.hex", res["ref_q"], "{:04x}"),
            (f"f{fid}_conf.hex", res["ref_conf"], "{:02x}"),
        ]:
            (out_dir / name).write_text("\n".join(fmt.format(int(v)) for v in arr.ravel()) + "\n")
        results.append((fid, int(res["refined"].sum()), int((res["ref_q"] != INVALID_Q).sum())))
    return results


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser()
    ap.add_argument("--export-prod", type=str, default="")
    ap.add_argument("--width", type=int, default=64)
    ap.add_argument("--height", type=int, default=24)
    ap.add_argument("--dmax", type=int, default=32)
    args = ap.parse_args()
    if args.export_prod:
        r = export_prod_top_vectors(args.export_prod, args.width, args.height, args.dmax)
        for fid, nref, nval in r:
            print(f"[stereo_v6_golden] frame={fid} valid={nval}/{args.width*args.height} zncc_refined={nref}")
