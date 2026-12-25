#!/usr/bin/env python3
"""
rtl_prod_golden_v61.py — Bit-Exact Production Pipeline Golden Vector Generator (v6.1 P0.1)

Generates bit-exact .hex test vectors matching:
  grid_lut_interp.v -> remap_bilinear.v -> ad_census7_omni.v (STRICT_MASK=1)
  -> sgm_5path_wta_fused.v (STRICT_C63=1, Q6) -> rect_join_v6.v -> zncc11_refine_v6.v

Supports:
  - D32 (64x24) and real D96 (160x24) disparity ranges
  - Identity LUT (dx=0, dy=0), subpixel LUT (dx=+0.5, dy=+0.5), non-zero vertical offset LUT (dx=-0.25, dy=+1.5)
  - Exact integer Q4 LUT interpolation & bilinear rounding + out-of-bounds rect_valid=0 mask propagation!
"""
import argparse
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "verification/sim_python") not in sys.path:
    sys.path.insert(0, str(ROOT / "verification/sim_python"))

import stereo_v6_golden as sv6


def make_textured_stereo_pair(W: int, H: int, seed: int, d_bg: int, d_fg: int):
    """Create rich-texture stereo pair with background disparity d_bg and foreground box disparity d_fg."""
    rng = np.random.default_rng(seed)
    base = rng.integers(30, 225, size=(H, W + d_fg + d_bg + 16), dtype=np.int32)
    # Add deterministic smooth + high-frequency texture so ZNCC refines plenty of pixels!
    yy, xx = np.indices((H, W + d_fg + d_bg + 16))
    tex = np.clip(
        (base * 3 + ((xx * 17 + yy * 29) % 80) + ((xx * 7 ^ yy * 13) & 31)) // 4,
        10, 245,
    ).astype(np.uint8)

    left = np.zeros((H, W), dtype=np.uint8)
    right = np.zeros((H, W), dtype=np.uint8)

    # Box region in the interior where disparity = d_fg
    bx0 = max(d_fg + 8, W // 3)
    bx1 = min(W - 8, bx0 + max(16, W // 3))
    by0 = max(4, H // 4)
    by1 = min(H - 4, H - H // 4)

    for y in range(H):
        for x in range(W):
            left[y, x] = tex[y, x + d_fg]
            right[y, x] = tex[y, x + d_fg + d_bg]

    # Stamp foreground box shifted by d_fg (so left[y, x] == right[y, x - d_fg]!)
    fg_rng = np.random.default_rng(seed + 777)
    fg_tex = fg_rng.integers(25, 235, size=(H, W), dtype=np.uint8)
    for y in range(by0, by1):
        for x in range(bx0, bx1):
            left[y, x] = fg_tex[y, x]
            xr = x - d_fg
            if 0 <= xr < W:
                right[y, xr] = fg_tex[y, x]
    return left, right


def build_affine_lut_q4(W: int, H: int, dx_q4: int, dy_q4: int):
    """Build 16x16 grid LUT nodes matching grid_lut_interp.v exact GW x GH layout."""
    GW = (W + 15) // 16 + 1
    GH = (H + 15) // 16 + 1
    sx = np.zeros((GH, GW), dtype=np.int16)
    sy = np.zeros((GH, GW), dtype=np.int16)
    for gy in range(GH):
        for gx in range(GW):
            sx[gy, gx] = np.int16(gx * 256 + dx_q4)
            sy[gy, gx] = np.int16(gy * 256 + dy_q4)
    return sx, sy


def eval_grid_lut_interp_exact(W: int, H: int, sx_grid: np.ndarray, sy_grid: np.ndarray):
    """Bit-exact integer match to hardware/fpga_core/grid_lut_interp.v."""
    px = np.zeros((H, W), dtype=np.int16)
    py = np.zeros((H, W), dtype=np.int16)
    for y in range(H):
        by = y >> 4
        fy = y & 15
        inv_fy = 16 - fy
        for x in range(W):
            bx = x >> 4
            fx = x & 15
            inv_fx = 16 - fx
            w00 = inv_fx * inv_fy
            w01 = fx * inv_fy
            w10 = inv_fx * fy
            w11 = fx * fy
            sum_x = (
                w00 * int(sx_grid[by, bx]) + w01 * int(sx_grid[by, bx + 1])
                + w10 * int(sx_grid[by + 1, bx]) + w11 * int(sx_grid[by + 1, bx + 1])
                + 128
            )
            sum_y = (
                w00 * int(sy_grid[by, bx]) + w01 * int(sy_grid[by, bx + 1])
                + w10 * int(sy_grid[by + 1, bx]) + w11 * int(sy_grid[by + 1, bx + 1])
                + 128
            )
            px[y, x] = np.int16(sum_x >> 8)
            py[y, x] = np.int16(sum_y >> 8)
    return px, py


def eval_remap_bilinear_exact(img: np.ndarray, px_q4: np.ndarray, py_q4: np.ndarray):
    """Bit-exact integer match to hardware/fpga_core/remap_bilinear.v."""
    H, W = img.shape
    out = np.zeros((H, W), dtype=np.uint8)
    ok = np.zeros((H, W), dtype=np.uint8)
    for y in range(H):
        for x in range(W):
            qx = int(px_q4[y, x])
            qy = int(py_q4[y, x])
            ix = qx >> 4
            iy = qy >> 4
            ax = qx & 15
            ay = qy & 15
            if 0 <= ix < W - 1 and 0 <= iy < H - 1:
                inv_ax = 16 - ax
                inv_ay = 16 - ay
                p00 = int(img[iy, ix])
                p01 = int(img[iy, ix + 1])
                p10 = int(img[iy + 1, ix])
                p11 = int(img[iy + 1, ix + 1])
                s = (
                    inv_ax * inv_ay * p00
                    + ax * inv_ay * p01
                    + inv_ax * ay * p10
                    + ax * ay * p11
                    + 128
                )
                out[y, x] = np.uint8((s >> 8) & 0xFF)
                ok[y, x] = 1
            else:
                out[y, x] = 0
                ok[y, x] = 0
    return out, ok


def write_hex_u8(path: Path, arr: np.ndarray):
    with open(path, "w", encoding="ascii") as f:
        for v in arr.reshape(-1):
            f.write(f"{int(v) & 0xFF:02x}\n")


def write_hex_u16(path: Path, arr: np.ndarray):
    with open(path, "w", encoding="ascii") as f:
        for v in arr.reshape(-1):
            f.write(f"{int(v) & 0xFFFF:04x}\n")


def export_case(out_dir: Path, name: str, W: int, H: int, D: int, seed: int,
                d_bg: int, d_fg: int, dx_l: int, dy_l: int, dx_r: int, dy_r: int):
    out_dir.mkdir(parents=True, exist_ok=True)
    raw_l, raw_r = make_textured_stereo_pair(W, H, seed, d_bg=d_bg, d_fg=d_fg)
    sx_l, sy_l = build_affine_lut_q4(W, H, dx_l, dy_l)
    sx_r, sy_r = build_affine_lut_q4(W, H, dx_r, dy_r)
    px_l, py_l = eval_grid_lut_interp_exact(W, H, sx_l, sy_l)
    px_r, py_r = eval_grid_lut_interp_exact(W, H, sx_r, sy_r)
    rect_l, ok_l = eval_remap_bilinear_exact(raw_l, px_l, py_l)
    rect_r, ok_r = eval_remap_bilinear_exact(raw_r, px_r, py_r)

    st = sv6.run_stereo_v6(
        rect_l, rect_r, ok_l=ok_l, ok_r=ok_r,
        dmax=D, frac=6, strict_mask=True, strict_c63=True, use_zncc=True,
    )

    write_hex_u8(out_dir / f"{name}_raw_l.hex", raw_l)
    write_hex_u8(out_dir / f"{name}_raw_r.hex", raw_r)
    write_hex_u8(out_dir / f"{name}_rect_l.hex", rect_l)
    write_hex_u8(out_dir / f"{name}_rect_r.hex", rect_r)
    write_hex_u16(out_dir / f"{name}_ref_q6.hex", st["ref_q"])
    write_hex_u8(out_dir / f"{name}_ref_conf.hex", st["ref_conf"])

    # Also write LUT node hex (4x16b = 64b per node: {ry, rx, ly, lx}) for direct TB loading
    with open(out_dir / f"{name}_lut.hex", "w", encoding="ascii") as f:
        GH, GW = sx_l.shape
        for gy in range(GH):
            for gx in range(GW):
                lx = int(sx_l[gy, gx]) & 0xFFFF
                ly = int(sy_l[gy, gx]) & 0xFFFF
                rx = int(sx_r[gy, gx]) & 0xFFFF
                ry = int(sy_r[gy, gx]) & 0xFFFF
                f.write(f"{ry:04x}{rx:04x}{ly:04x}{lx:04x}\n")

    zncc_cnt = int(((st["ref_conf"] & 0x80) != 0).sum())
    val_cnt = int((st["ref_q"] != 65535).sum())
    print(f"[EXPORT] {name}: {W}x{H} D{D} dL=({dx_l},{dy_l}) dR=({dx_r},{dy_r}) okL={int(ok_l.sum())} valid_disp={val_cnt} zncc_ref={zncc_cnt}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir", type=str, default="D:/FPGA/.sim_out/v61/prod_vec")
    args = ap.parse_args()
    od = Path(args.out_dir)

    # 1. D32 64x24: Identity remap (dx=0, dy=0)
    export_case(od, "d32_ident", 64, 24, 32, seed=6101, d_bg=5, d_fg=12, dx_l=0, dy_l=0, dx_r=0, dy_r=0)
    # 2. D32 64x24: Subpixel remap (dx=+0.5=+8, dy=+0.5=+8)
    export_case(od, "d32_subpix", 64, 24, 32, seed=6102, d_bg=6, d_fg=14, dx_l=8, dy_l=8, dx_r=8, dy_r=8)
    # 3. D32 64x24: Non-zero vertical offset remap (L: dx=-0.25=-4, dy=+1.5=+24; R: dx=+0.25=+4, dy=+1.5=+24)
    export_case(od, "d32_voff", 64, 24, 32, seed=6103, d_bg=5, d_fg=13, dx_l=-4, dy_l=24, dx_r=4, dy_r=24)
    # 4. Real D96 144x24: Identity + Subpixel with real D96 disparity (bg=18, fg=68!)
    export_case(od, "d96_subpix", 144, 24, 96, seed=6104, d_bg=18, d_fg=68, dx_l=8, dy_l=8, dx_r=8, dy_r=8)
    print("PASS: rtl_prod_golden_v61 exported all 4 production vector sets!")


if __name__ == "__main__":
    main()
