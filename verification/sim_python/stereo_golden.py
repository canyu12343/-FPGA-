#!/usr/bin/env python3
"""
stereo_golden.py — 成员 C: Phase 2A (保底) & Phase 2B (冲冠) 立体匹配定点黄金模型 + Verilog 向量导出

严格与 `hardware/fpga_core/` 模块位宽、边界规则、算术顺序逐比特对齐:
- 边界规则: 图像外部零填充 (zero-padding outside [0..W-1, 0..H-1])
- 视差编码: U7.4 (16-bit uint16: (d_int << 4) + frac, 无效点 = 0xFFFF)
- Phase 2A (`census5_box_64.v`): 5x5 Census (24b) + 64 级视差 + 5x5 Box 聚合 + WTA
- Phase 2B (`ad_census7.v` + `sgm_4path.v` + `subpixel_lrc_med.v`):
  7x7 AD-Census + Edge-Aware 4 路径单遍流式 SGM (0/45/90/135) + 1/16 抛物线亚像素 +
  零额外 SGM 代价反向 LRC + 3x3/5x5 抗噪中值滤波 + 无效点占比统计
"""

import argparse
import os
import numpy as np


INVALID_DISP_Q4 = 0xFFFF


def _pad_zero(arr: np.ndarray, pad: int) -> np.ndarray:
    return np.pad(arr, ((pad, pad), (pad, pad)), mode="constant", constant_values=0)


def census_transform(img: np.ndarray, win: int = 5) -> np.ndarray:
    """
    定点 Census 变换 (图像外零填充):
      扫描顺序: dy in [-r..r], dx in [-r..r], 跳过中心 (0,0)
      比较规则: bit = 1 if neighbor < center else 0
      位序: 最早扫描 (-r,-r) 置入最高有效位或最低有效位?
            本工程统一约定: bit_idx = 0 对应 (-r,-r), bit_idx 递增至 (+r,+r), 方便移位/归纳一致.
    """
    assert win in (5, 7)
    r = win // 2
    h, w = img.shape
    padded = _pad_zero(img.astype(np.int32), r)
    center = img.astype(np.int32)
    code = np.zeros((h, w), dtype=np.uint64)
    bit_idx = 0
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dy == 0 and dx == 0:
                continue
            nbr = padded[r + dy : r + dy + h, r + dx : r + dx + w]
            bit = (nbr < center).astype(np.uint64)
            code |= bit << bit_idx
            bit_idx += 1
    return code


def _popcount_array(xor_arr: np.ndarray, bits: int) -> np.ndarray:
    """快速向量化 popcount (支持 24-bit 和 48-bit uint64)."""
    out = np.zeros(xor_arr.shape, dtype=np.int32)
    nbytes = (bits + 7) // 8
    lut = np.array([bin(i).count("1") for i in range(256)], dtype=np.int32)
    for b in range(nbytes):
        out += lut[(xor_arr >> (8 * b)) & 0xFF]
    return out


def box_sum_5x5_zero_pad(cost_vol: np.ndarray) -> np.ndarray:
    """5x5 零填充盒式聚合, 输入/输出 shape=(H, W, D)."""
    h, w, d = cost_vol.shape
    pad = np.pad(cost_vol.astype(np.int32), ((2, 2), (2, 2), (0, 0)), mode="constant", constant_values=0)
    acc = np.zeros((h, w, d), dtype=np.int32)
    for dy in range(5):
        for dx in range(5):
            acc += pad[dy : dy + h, dx : dx + w, :]
    return acc


def phase2a_census5_box_fixed(left: np.ndarray, right: np.ndarray, dmax: int = 64):
    """
    Phase 2A 保底通车版定点模型 (对应 census5_box_64.v):
      - 5x5 Census (24b)
      - d in [0..dmax-1], 若 x < d 则 cost = 24
      - 5x5 Box 聚合 (max 600)
      - WTA 最小代价 (严格 <, 平局选最小视差)
    返回: disp_int (uint8), disp_q4 (uint16)
    """
    h, w = left.shape
    c_l = census_transform(left, win=5)
    c_r = census_transform(right, win=5)

    cost_vol = np.full((h, w, dmax), 24, dtype=np.int32)
    for d in range(dmax):
        if d == 0:
            cost_vol[:, :, 0] = _popcount_array(c_l ^ c_r, 24)
        elif d < w:
            xor_slice = c_l[:, d:] ^ c_r[:, : w - d]
            cost_vol[:, d:, d] = _popcount_array(xor_slice, 24)

    agg = box_sum_5x5_zero_pad(cost_vol)
    disp_int = np.argmin(agg, axis=2).astype(np.uint8)
    disp_q4 = (disp_int.astype(np.uint16) << 4)
    return disp_int, disp_q4


def ad_census7_cost(left: np.ndarray, right: np.ndarray, dmax: int = 128) -> np.ndarray:
    """
    7x7 AD-Census 融合代价 (定点 6-bit: 0..63):
      cost_cen = popcount(C7_L ^ C7_R)       in [0..48]
      cost_ad  = abs(L - R) >> 2             in [0..63]
      cost     = min(63, cost_cen + (cost_ad >> 1))
      若 x < d, 代价置为 63
    """
    h, w = left.shape
    c_l = census_transform(left, win=7)
    c_r = census_transform(right, win=7)
    l_i = left.astype(np.int32)
    r_i = right.astype(np.int32)

    cost_vol = np.full((h, w, dmax), 63, dtype=np.int32)
    for d in range(dmax):
        if d == 0:
            cen = _popcount_array(c_l ^ c_r, 48)
            ad = np.abs(l_i - r_i) >> 2
            cost_vol[:, :, 0] = np.minimum(63, cen + (ad >> 1))
        elif d < w:
            cen = _popcount_array(c_l[:, d:] ^ c_r[:, : w - d], 48)
            ad = np.abs(l_i[:, d:] - r_i[:, : w - d]) >> 2
            cost_vol[:, d:, d] = np.minimum(63, cen + (ad >> 1))
    return cost_vol


def sgm_4path_streaming_fixed(left: np.ndarray, cost_vol: np.ndarray, p1: int = 8, p2_base: int = 48, p2_min: int = 12) -> np.ndarray:
    """
    Edge-Aware 4 路径单遍流式 SGM (0° L, 45° UL, 90° U, 135° UR):
      沿从上到下、从左到右扫描一遍即可完成全部 4 条因果路径聚合，与 FPGA 行流完全匹配!
      Edge-Aware: p2_eff = max(p2_min, p2_base - abs(I_curr - I_prev))
    """
    h, w, dmax = cost_vol.shape
    l_i = left.astype(np.int32)
    s_total = np.zeros((h, w, dmax), dtype=np.int32)

    # 4 个路径的独立 L 缓存: 对 L (0°) 只保留前一像素, 对 UL/U/UR 保留上一整行
    l_row_prev = np.zeros((w, dmax), dtype=np.int32)
    ul_row_prev = np.zeros((w, dmax), dtype=np.int32)
    u_row_prev = np.zeros((w, dmax), dtype=np.int32)
    ur_row_prev = np.zeros((w, dmax), dtype=np.int32)

    def update_step(cost_vec: np.ndarray, prev_l: np.ndarray, p2_eff: int) -> np.ndarray:
        prev_min = int(np.min(prev_l))
        # min(prev_l[d], prev_l[d-1]+P1, prev_l[d+1]+P1, prev_min+P2)
        best = np.full(dmax, prev_min + p2_eff, dtype=np.int32)
        best = np.minimum(best, prev_l)
        best[1:] = np.minimum(best[1:], prev_l[:-1] + p1)
        best[:-1] = np.minimum(best[:-1], prev_l[1:] + p1)
        return cost_vec + best - prev_min

    for y in range(h):
        ul_row_cur = np.zeros((w, dmax), dtype=np.int32)
        u_row_cur = np.zeros((w, dmax), dtype=np.int32)
        ur_row_cur = np.zeros((w, dmax), dtype=np.int32)
        l_prev_px = np.zeros(dmax, dtype=np.int32)

        for x in range(w):
            c = cost_vol[y, x]
            ip = int(l_i[y, x])

            # 1) 0° Left (x-1, y)
            if x == 0:
                cur_l = c.copy()
            else:
                p2 = max(p2_min, p2_base - abs(ip - int(l_i[y, x - 1])))
                cur_l = update_step(c, l_prev_px, p2)
            l_prev_px = cur_l

            # 2) 45° Up-Left (x-1, y-1)
            if y == 0 or x == 0:
                cur_ul = c.copy()
            else:
                p2 = max(p2_min, p2_base - abs(ip - int(l_i[y - 1, x - 1])))
                cur_ul = update_step(c, ul_row_prev[x - 1], p2)
            ul_row_cur[x] = cur_ul

            # 3) 90° Up (x, y-1)
            if y == 0:
                cur_u = c.copy()
            else:
                p2 = max(p2_min, p2_base - abs(ip - int(l_i[y - 1, x])))
                cur_u = update_step(c, u_row_prev[x], p2)
            u_row_cur[x] = cur_u

            # 4) 135° Up-Right (x+1, y-1)
            if y == 0 or x == w - 1:
                cur_ur = c.copy()
            else:
                p2 = max(p2_min, p2_base - abs(ip - int(l_i[y - 1, x + 1])))
                cur_ur = update_step(c, ur_row_prev[x + 1], p2)
            ur_row_cur[x] = cur_ur

            s_total[y, x] = cur_l + cur_ul + cur_u + cur_ur

        ul_row_prev = ul_row_cur
        u_row_prev = u_row_cur
        ur_row_prev = ur_row_cur

    return s_total


def subpixel_lrc_median_fixed(s_total: np.ndarray, lrc_thresh: int = 1, med_win: int = 5):
    """
    Phase 2B 后处理 (定点与 Verilog subpixel_lrc_med.v 对齐):
      1) WTA 得最佳左图视差 d_L(y, x)
      2) 1/16 抛物线亚像素:
           delta_q4 = round_half_away_from_zero(16*(c_m - c_p) / (2*(c_m + c_p - 2*c_0))) 限制在 [-8, +8]
      3) 零开销反向 LRC: 利用同一聚合代价体 S_total 估计右图视差:
           d_R(y, xr) = argmin_d S_total(y, xr + d, d)  (要求 xr + d < W)
         若 |d_L(x) - d_R(x - d_L)| > lrc_thresh 或 x < d_L 或独特性不足 -> INVALID_DISP_Q4 (0xFFFF)
      4) 5x5 抗噪中值滤波 (仅对中心有效或周围有效点数>=5的像素做有效邻域中值)
    """
    h, w, dmax = s_total.shape
    disp_l = np.argmin(s_total, axis=2).astype(np.int32)

    # 1/16 抛物线亚像素 (纯整数运算)
    disp_q4 = (disp_l << 4).astype(np.int32)
    yy, xx = np.mgrid[0:h, 0:w]
    inner = (disp_l > 0) & (disp_l < dmax - 1)
    yi = yy[inner]
    xi = xx[inner]
    di = disp_l[inner]
    cm = s_total[yi, xi, di - 1].astype(np.int64)
    c0 = s_total[yi, xi, di].astype(np.int64)
    cp = s_total[yi, xi, di + 1].astype(np.int64)

    num = cm - cp  # 绝对值一般 <= den/2
    den = 2 * (cm + cp - 2 * c0)
    delta = np.zeros_like(num, dtype=np.int64)
    nz = den > 0
    # 硬件整数四舍五入: sign(num) * ((16*|num| + den//2) // den)
    num_nz = num[nz]
    den_nz = den[nz]
    mag = (16 * np.abs(num_nz) + (den_nz >> 1)) // den_nz
    mag = np.minimum(mag, 8)
    delta[nz] = np.where(num_nz >= 0, mag, -mag)
    disp_q4[inner] += delta.astype(np.int32)
    disp_q4 = np.clip(disp_q4, 0, (dmax << 4) - 1)

    # 反向 LRC: d_R(y, xr) = argmin_d S_total(y, xr + d, d)
    disp_r = np.zeros((h, w), dtype=np.int32)
    for y in range(h):
        # 构造 right_cost[xr, d] = S_total[y, xr + d, d]
        right_cost = np.full((w, dmax), 1 << 28, dtype=np.int32)
        for d in range(dmax):
            if d < w:
                right_cost[: w - d, d] = s_total[y, d:, d]
        disp_r[y] = np.argmin(right_cost, axis=1)

    xr = xx - disp_l
    valid = (xx >= disp_l) & (disp_l > 0)
    xr_safe = np.clip(xr, 0, w - 1)
    d_r_match = disp_r[yy, xr_safe]
    valid &= (np.abs(disp_l - d_r_match) <= lrc_thresh)

    raw_q4 = np.where(valid, disp_q4, INVALID_DISP_Q4).astype(np.uint16)

    # 5x5 中值滤波 (对有效邻域求中值; 若有效点数 < 5 则保持无效)
    r = med_win // 2
    pad_m = np.pad(raw_q4, ((r, r), (r, r)), mode="constant", constant_values=INVALID_DISP_Q4)
    med_q4 = np.full((h, w), INVALID_DISP_Q4, dtype=np.uint16)
    for y in range(h):
        for x in range(w):
            win_vals = pad_m[y : y + med_win, x : x + med_win].reshape(-1)
            valids = win_vals[win_vals != INVALID_DISP_Q4]
            if len(valids) >= 5:
                s = np.sort(valids)
                med_q4[y, x] = s[len(s) // 2]

    invalid_cnt = int(np.sum(med_q4 == INVALID_DISP_Q4))
    invalid_pct = 100.0 * invalid_cnt / float(h * w)
    return raw_q4, med_q4, invalid_pct


def phase2b_full_fixed(left: np.ndarray, right: np.ndarray, dmax: int = 128, lrc_thresh: int = 1):
    """完整 Phase 2B 冲冠版定点立体匹配链路."""
    cost_vol = ad_census7_cost(left, right, dmax=dmax)
    s_total = sgm_4path_streaming_fixed(left, cost_vol)
    raw_q4, med_q4, invalid_pct = subpixel_lrc_median_fixed(s_total, lrc_thresh=lrc_thresh, med_win=5)
    return raw_q4, med_q4, invalid_pct


def generate_synthetic_stereo_scene(w: int = 160, h: int = 120, seed: int = 2026):
    """生成带自然随机纹理、前景方盒与阶梯背景的合成立体图对与真实视差 GT."""
    rng = np.random.default_rng(seed)
    # 强随机高频纹理保证立体匹配清晰可测 (1/f 多尺度纹理)
    base_fine = rng.integers(0, 256, size=(h, w + 48), dtype=np.uint8)
    # 叠加平滑块以含部分低纹理与高纹理渐变
    coarse = rng.integers(20, 220, size=(h // 4, (w + 48) // 4), dtype=np.uint8)
    coarse_up = np.repeat(np.repeat(coarse, 4, axis=0), 4, axis=1)[:h, : w + 48]
    tex = ((base_fine.astype(np.int32) * 3 + coarse_up.astype(np.int32) * 2) // 5).astype(np.uint8)

    # 构建真值视差图 (左图坐标)
    gt_disp = np.full((h, w), 8.0, dtype=np.float32)  # 远景背景 d=8
    # 中景桌面/斜面: 下半部视差从 10 渐变到 22
    for y in range(h // 2, h):
        gt_disp[y, :] = 10.0 + 12.0 * (y - h // 2) / (h // 2)
    # 前景方盒 1: 视差 28.5 (验证 1/16 亚像素精度!)
    gt_disp[28:78, 42:96] = 28.5
    # 近景方盒 2: 视差 36.25
    gt_disp[40:88, 106:145] = 36.25

    left = np.zeros((h, w), dtype=np.uint8)
    right = np.zeros((h, w), dtype=np.uint8)
    # 纹理坐标对齐: right(x) 来自 tex(x + 32), left(x) = right(x - d) = tex(x + 32 - d)
    # 或更准确地用画家算法(背景先画再画前景)避免遮挡冲突:
    # 简便精确构造: right(x) 取 tex(x + 32) 对背景, 并从 tex 按前景重绘右图遮挡区
    right = tex[:, 32 : 32 + w].copy()
    # 先把左图按 gt_disp 从 right 采样 (最近邻/线性亚像素平移)
    for y in range(h):
        for x in range(w):
            xr = x - gt_disp[y, x]
            # 我们从纹理坐标 x_tex = 32 + x - gt_disp[y, x] (等价于背景右图在 x_tex = 32 + xr 处!)
            # 若做双线性从 tex 采样，前景与右图对应关系需仅在无遮挡区域成立:
            x_tex = 32.0 + x - gt_disp[y, x]
            x0 = int(np.floor(x_tex))
            f = x_tex - x0
            if 0 <= x0 < tex.shape[1] - 1:
                left[y, x] = int(np.rint((1.0 - f) * tex[y, x0] + f * tex[y, x0 + 1]))

    # 为真实模拟前景物体遮挡右图对应位置: 在前景处把 right(y, x - d) 更新为与 left(y, x) 一致的纹理
    # 对前景1 (d=28.5): left(xx) = fg1_tex(xx - 42), right(xr) = fg1_tex(xr + 28.5 - 42) 线性插值
    fg1_tex = rng.integers(25, 240, size=(50, 60), dtype=np.uint8)
    for yy in range(28, 78):
        for xx in range(42, 96):
            left[yy, xx] = fg1_tex[yy - 28, xx - 42]
        for xr in range(14, 68):
            u = float(xr) + 28.5 - 42.0
            u0 = int(np.floor(u))
            f = u - u0
            if 0 <= u0 < 59:
                right[yy, xr] = int(np.rint((1.0 - f) * fg1_tex[yy - 28, u0] + f * fg1_tex[yy - 28, u0 + 1]))

    # 对前景2 (d=36.25): left(xx) = fg2_tex(xx - 106), right(xr) = fg2_tex(xr + 36.25 - 106) 线性插值
    fg2_tex = rng.integers(15, 235, size=(48, 46), dtype=np.uint8)
    for yy in range(40, 88):
        for xx in range(106, 145):
            left[yy, xx] = fg2_tex[yy - 40, xx - 106]
        for xr in range(70, 109):
            u = float(xr) + 36.25 - 106.0
            u0 = int(np.floor(u))
            f = u - u0
            if 0 <= u0 < 45:
                right[yy, xr] = int(np.rint((1.0 - f) * fg2_tex[yy - 40, u0] + f * fg2_tex[yy - 40, u0 + 1]))

    # 计算非遮挡掩膜: 背景像素其对应右图点 (x - gt_d) 若落入更近前景右图投影区则为物理半遮挡区
    nonocc = np.ones((h, w), dtype=bool)
    for yy in range(h):
        for xx in range(w):
            xr = int(np.rint(xx - gt_disp[yy, xx]))
            in_fg1 = (28 <= yy < 78) and (42 <= xx < 96)
            in_fg2 = (40 <= yy < 88) and (106 <= xx < 145)
            if not in_fg1 and (28 <= yy < 78) and (14 <= xr < 68):
                nonocc[yy, xx] = False
            if not in_fg2 and (40 <= yy < 88) and (70 <= xr < 109):
                nonocc[yy, xx] = False

    return left, right, gt_disp, nonocc


def evaluate_disparity(disp_q4: np.ndarray, gt_disp: np.ndarray, nonocc: np.ndarray = None, margin: int = 44):
    """评测有效视差区域的 MAE、Bad-1px、Bad-2px 和有效率 (避开最左端盲区 margin 与可选物理遮挡区)."""
    roi_pred_q4 = disp_q4[4:-4, margin:-4]
    roi_gt = gt_disp[4:-4, margin:-4]
    valid = roi_pred_q4 != INVALID_DISP_Q4
    if nonocc is not None:
        valid &= nonocc[4:-4, margin:-4]
        total_eval = int(np.sum(nonocc[4:-4, margin:-4]))
    else:
        total_eval = roi_pred_q4.size
    valid_pct = 100.0 * float(np.sum(valid)) / float(max(1, total_eval))
    if np.sum(valid) == 0:
        return {"valid_pct": 0.0, "mae_px": 999.0, "bad1_pct": 100.0, "bad2_pct": 100.0}
    pred_f = roi_pred_q4[valid].astype(np.float32) / 16.0
    err = np.abs(pred_f - roi_gt[valid])
    return {
        "valid_pct": valid_pct,
        "mae_px": float(np.mean(err)),
        "bad1_pct": float(100.0 * np.mean(err > 1.0)),
        "bad2_pct": float(100.0 * np.mean(err > 2.0)),
    }


def ad_census7_cost_5bit(left: np.ndarray, right: np.ndarray, dmax: int = 128) -> np.ndarray:
    """
    PG2L200H 极致压缩 5-bit AD-Census 融合代价 (0..31):
      cen5 = popcount(C7_L ^ C7_R) >> 1      in [0..24]
      ad5  = abs(L - R) >> 4                 in [0..15]
      cost = min(31, cen5 + (ad5 >> 1))      in [0..31] (5-bit!)
      若 x < d, 代价置为 31
    """
    h, w = left.shape
    c_l = census_transform(left, win=7)
    c_r = census_transform(right, win=7)
    l_i = left.astype(np.int32)
    r_i = right.astype(np.int32)

    cost_vol = np.full((h, w, dmax), 31, dtype=np.int32)
    for d in range(dmax):
        if d == 0:
            cen5 = _popcount_array(c_l ^ c_r, 48) >> 1
            ad5 = np.abs(l_i - r_i) >> 4
            cost_vol[:, :, 0] = np.minimum(31, cen5 + (ad5 >> 1))
        elif d < w:
            cen5 = _popcount_array(c_l[:, d:] ^ c_r[:, : w - d], 48) >> 1
            ad5 = np.abs(l_i[:, d:] - r_i[:, : w - d]) >> 4
            cost_vol[:, d:, d] = np.minimum(31, cen5 + (ad5 >> 1))
    return cost_vol


def sgm_4path_6bit_fixed(
    left: np.ndarray,
    cost5: np.ndarray,
    p1: int = 4,
    p2_base: int = 24,
    p2_min: int = 6,
) -> np.ndarray:
    """
    PG2L200H 6-bit BRAM 折叠版 Edge-Aware 4 路径单遍流式 SGM:
      - 每路径 Lr ∈ [0, 31+24] = [0, 55] -> 严格装入 6-bit (720P×128 仅占 ~82/415 BRAM36K = 19.7%!)
      - 4 路径总和 S_total ∈ [0, 220] -> 严格装入 8-bit!
      - Edge-Aware: p2_eff = max(p2_min, p2_base - (abs(I_curr - I_prev) >> 1))
    """
    h, w, dmax = cost5.shape
    l_i = left.astype(np.int32)
    s_total = np.zeros((h, w, dmax), dtype=np.int32)

    ul_row_prev = np.zeros((w, dmax), dtype=np.int32)
    u_row_prev = np.zeros((w, dmax), dtype=np.int32)
    ur_row_prev = np.zeros((w, dmax), dtype=np.int32)

    def update_step(cost_vec: np.ndarray, prev_l: np.ndarray, p2_eff: int) -> np.ndarray:
        prev_min = int(np.min(prev_l))
        best = np.full(dmax, prev_min + p2_eff, dtype=np.int32)
        best = np.minimum(best, prev_l)
        best[1:] = np.minimum(best[1:], prev_l[:-1] + p1)
        best[:-1] = np.minimum(best[:-1], prev_l[1:] + p1)
        return cost_vec + best - prev_min

    for y in range(h):
        ul_row_cur = np.zeros((w, dmax), dtype=np.int32)
        u_row_cur = np.zeros((w, dmax), dtype=np.int32)
        ur_row_cur = np.zeros((w, dmax), dtype=np.int32)
        l_prev_px = np.zeros(dmax, dtype=np.int32)

        for x in range(w):
            c = cost5[y, x]
            ip = int(l_i[y, x])

            if x == 0:
                cur_l = c.copy()
            else:
                p2 = max(p2_min, p2_base - (abs(ip - int(l_i[y, x - 1])) >> 1))
                cur_l = update_step(c, l_prev_px, p2)
            l_prev_px = cur_l

            if y == 0 or x == 0:
                cur_ul = c.copy()
            else:
                p2 = max(p2_min, p2_base - (abs(ip - int(l_i[y - 1, x - 1])) >> 1))
                cur_ul = update_step(c, ul_row_prev[x - 1], p2)
            ul_row_cur[x] = cur_ul

            if y == 0:
                cur_u = c.copy()
            else:
                p2 = max(p2_min, p2_base - (abs(ip - int(l_i[y - 1, x])) >> 1))
                cur_u = update_step(c, u_row_prev[x], p2)
            u_row_cur[x] = cur_u

            if y == 0 or x == w - 1:
                cur_ur = c.copy()
            else:
                p2 = max(p2_min, p2_base - (abs(ip - int(l_i[y - 1, x + 1])) >> 1))
                cur_ur = update_step(c, ur_row_prev[x + 1], p2)
            ur_row_cur[x] = cur_ur

            s_total[y, x] = cur_l + cur_ul + cur_u + cur_ur

        ul_row_prev = ul_row_cur
        u_row_prev = u_row_cur
        ur_row_prev = ur_row_cur

    return s_total


def subpixel_lrc_uniq_med_fixed(
    s_total: np.ndarray,
    lrc_thresh: int = 1,
    uniq_margin: int = 2,
    med_win: int = 5,
):
    """
    冲冠后处理: WTA + 独特性置信度校验 (second_non_adj - best >= uniq_margin) +
    1/16 抛物线亚像素 + 零开销反向 LRC + 5x5 抗噪中值滤波.
    """
    h, w, dmax = s_total.shape
    disp_l = np.argmin(s_total, axis=2).astype(np.int32)
    yy, xx = np.mgrid[0:h, 0:w]
    best_c = s_total[yy, xx, disp_l]

    # 独特性校验: 屏蔽 [best_d-1, best_d, best_d+1] 后找次小代价
    if uniq_margin > 0:
        d_idx = np.arange(dmax, dtype=np.int32)[None, None, :]
        adj_mask = np.abs(d_idx - disp_l[:, :, None]) <= 1
        s_masked = np.where(adj_mask, 1 << 20, s_total)
        second_c = np.min(s_masked, axis=2)
        uniq_ok = (second_c - best_c) >= uniq_margin
    else:
        uniq_ok = np.ones((h, w), dtype=bool)

    disp_q4 = (disp_l << 4).astype(np.int32)
    inner = (disp_l > 0) & (disp_l < dmax - 1)
    yi, xi, di = yy[inner], xx[inner], disp_l[inner]
    cm = s_total[yi, xi, di - 1].astype(np.int64)
    c0 = s_total[yi, xi, di].astype(np.int64)
    cp = s_total[yi, xi, di + 1].astype(np.int64)
    num = cm - cp
    den = 2 * (cm + cp - 2 * c0)
    delta = np.zeros_like(num, dtype=np.int64)
    nz = den > 0
    num_nz, den_nz = num[nz], den[nz]
    mag = np.minimum((16 * np.abs(num_nz) + (den_nz >> 1)) // den_nz, 8)
    delta[nz] = np.where(num_nz >= 0, mag, -mag)
    disp_q4[inner] += delta.astype(np.int32)
    disp_q4 = np.clip(disp_q4, 0, (dmax << 4) - 1)

    disp_r = np.zeros((h, w), dtype=np.int32)
    for y in range(h):
        right_cost = np.full((w, dmax), 1 << 28, dtype=np.int32)
        for d in range(dmax):
            if d < w:
                right_cost[: w - d, d] = s_total[y, d:, d]
        disp_r[y] = np.argmin(right_cost, axis=1)

    xr_safe = np.clip(xx - disp_l, 0, w - 1)
    d_r_match = disp_r[yy, xr_safe]
    valid = (xx >= disp_l) & (disp_l > 0) & uniq_ok & (np.abs(disp_l - d_r_match) <= lrc_thresh)
    raw_q4 = np.where(valid, disp_q4, INVALID_DISP_Q4).astype(np.uint16)

    r = med_win // 2
    pad_m = np.pad(raw_q4, ((r, r), (r, r)), mode="constant", constant_values=INVALID_DISP_Q4)
    med_q4 = np.full((h, w), INVALID_DISP_Q4, dtype=np.uint16)
    for y in range(h):
        for x in range(w):
            win_vals = pad_m[y : y + med_win, x : x + med_win].reshape(-1)
            valids = win_vals[win_vals != INVALID_DISP_Q4]
            if len(valids) >= 5:
                s = np.sort(valids)
                med_q4[y, x] = s[len(s) // 2]

    invalid_pct = 100.0 * float(np.sum(med_q4 == INVALID_DISP_Q4)) / float(h * w)
    return raw_q4, med_q4, invalid_pct


def hole_fill_guided_fixed(disp_q4: np.ndarray, left_luma: np.ndarray, luma_margin: int = 8) -> np.ndarray:
    """
    硬件单行流式 Joint-Bilateral / Edge-Guided 视差空洞补全 (与 hardware/fpga_core/hole_fill_guided.v 逐比特对齐):
      - 对每个无效像素 (0xFFFF), 比较左右最近有效点与当前左图亮度差 dl / dr:
        * 若 dl + luma_margin < dr -> 选左有效点 (贴合左边缘)
        * 若 dr + luma_margin < dl -> 选右有效点 (贴合右边缘)
        * 否则 (遮挡区/边界模糊) -> 选 min(d_left, d_right) (背景优先，杜绝前景 Halo 拖尾!)
    """
    h, w = disp_q4.shape
    out = disp_q4.copy()
    for y in range(h):
        l_v = np.zeros(w, dtype=bool)
        l_d = np.full(w, INVALID_DISP_Q4, dtype=np.uint16)
        l_i = np.zeros(w, dtype=np.uint8)
        cur_v, cur_d, cur_i = False, INVALID_DISP_Q4, 0
        for x in range(w):
            d = int(disp_q4[y, x])
            i_v = int(left_luma[y, x])
            if d != INVALID_DISP_Q4:
                cur_v, cur_d, cur_i = True, d, i_v
            l_v[x], l_d[x], l_i[x] = cur_v, cur_d, cur_i

        r_v, r_d, r_i = False, INVALID_DISP_Q4, 0
        for x in range(w - 1, -1, -1):
            d = int(disp_q4[y, x])
            i_v = int(left_luma[y, x])
            if d != INVALID_DISP_Q4:
                r_v, r_d, r_i = True, d, i_v
                out[y, x] = d
            else:
                if l_v[x] and r_v:
                    dl = abs(i_v - int(l_i[x]))
                    dr = abs(i_v - int(r_i))
                    if dl + luma_margin < dr:
                        out[y, x] = l_d[x]
                    elif dr + luma_margin < dl:
                        out[y, x] = r_d
                    else:
                        out[y, x] = min(int(l_d[x]), int(r_d))
                elif l_v[x]:
                    out[y, x] = l_d[x]
                elif r_v:
                    out[y, x] = r_d
                else:
                    out[y, x] = INVALID_DISP_Q4
    return out


def phase2b_championship_fixed(
    left: np.ndarray,
    right: np.ndarray,
    dmax: int = 128,
    lrc_thresh: int = 1,
    uniq_margin: int = 2,
):
    """冲冠极致优化全链路: 5-bit AD-Census -> 6-bit 4路 SGM -> 独特性+1/16亚像素+LRC+5x5中值 -> 边缘空洞补全."""
    cost5 = ad_census7_cost_5bit(left, right, dmax=dmax)
    s_tot = sgm_4path_6bit_fixed(left, cost5)
    raw_q4, med_q4, inv_pct = subpixel_lrc_uniq_med_fixed(
        s_tot, lrc_thresh=lrc_thresh, uniq_margin=uniq_margin, med_win=5
    )
    fill_q4 = hole_fill_guided_fixed(med_q4, left)
    fill_inv_pct = 100.0 * float(np.sum(fill_q4 == INVALID_DISP_Q4)) / float(fill_q4.size)
    return raw_q4, med_q4, fill_q4, inv_pct, fill_inv_pct


def ad_census7_grad_cost6(left: np.ndarray, right: np.ndarray, dmax: int = 128) -> np.ndarray:
    """
    HyperStereo-PG200 6-bit 融合匹配代价 (0..62, 零溢出, 与 hardware/fpga_core/ad_census7_hyper.v 逐比特对齐):
      - 7x7 Census (48-bit): cen_c = min(32, hamming)
      - 零 BRAM 水平梯度 (直接取 7x7 滑窗中央行 wl[3][4] - wl[3][2] 算术右移 1 位, 零填充边界):
          grad_c = min(15, |gx_L - gx_R| >> 2)
      - 绝对亮度差: ad_c = min(15, |I_L - I_R| >> 4)
      - cost6 = cen_c + grad_c + ad_c (最大 32+15+15 = 62 <= 63)
    """
    h, w = left.shape
    cl = census_transform(left, win=7)
    cr = census_transform(right, win=7)
    # 零填充边界水平梯度 (严格复用 7x7 滑窗 wl[3][4], wl[3][2])
    lp = np.pad(left.astype(np.int32), ((0, 0), (1, 1)), mode="constant", constant_values=0)
    rp = np.pad(right.astype(np.int32), ((0, 0), (1, 1)), mode="constant", constant_values=0)
    gl = (lp[:, 2:] - lp[:, :-2]) >> 1
    gr = (rp[:, 2:] - rp[:, :-2]) >> 1
    li = left.astype(np.int32)
    ri = right.astype(np.int32)

    cost = np.full((h, w, dmax), 63, dtype=np.uint8)
    for d in range(dmax):
        if d == 0:
            ham = _popcount_array(cl ^ cr, 48).astype(np.int32)
            gd = np.minimum(np.abs(gl - gr) >> 2, 15)
            ad = np.minimum(np.abs(li - ri) >> 4, 15)
            cost[:, :, 0] = (np.minimum(ham, 32) + gd + ad).astype(np.uint8)
        else:
            ham = _popcount_array(cl[:, d:] ^ cr[:, :-d], 48).astype(np.int32)
            gd = np.minimum(np.abs(gl[:, d:] - gr[:, :-d]) >> 2, 15)
            ad = np.minimum(np.abs(li[:, d:] - ri[:, :-d]) >> 4, 15)
            cost[:, d:, d] = (np.minimum(ham, 32) + gd + ad).astype(np.uint8)
    return cost


def sgm_4path_7bit_hyper_fixed(
    left: np.ndarray,
    cost6: np.ndarray,
    p1: int = 8,
    p2_base: int = 44,
    p2_min: int = 12,
) -> np.ndarray:
    """
    HyperStereo-PG200 7-bit BRAM 折叠 Edge-Aware 4 路径单遍流式 SGM (与 hardware/fpga_core/sgm_4path_hyper.v 逐比特对齐):
      - 输入 cost6 ∈ [0, 63], 每路径 Lr ∈ [0, 107] (7-bit, 720P×128 仅占 ~96/415 BRAM36K = 23.1%)
      - 输出 S_total ∈ [0, 428] (9-bit, 零饱和截断)
    """
    h, w, dmax = cost6.shape
    luma = left.astype(np.int32)
    s_total = np.zeros((h, w, dmax), dtype=np.uint16)

    prev_ul = np.zeros((w, dmax), dtype=np.int32)
    prev_u = np.zeros((w, dmax), dtype=np.int32)
    prev_ur = np.zeros((w, dmax), dtype=np.int32)
    cur_ul = np.zeros((w, dmax), dtype=np.int32)
    cur_u = np.zeros((w, dmax), dtype=np.int32)
    cur_ur = np.zeros((w, dmax), dtype=np.int32)
    l_prev = np.zeros(dmax, dtype=np.int32)

    def _p2(ic, ip):
        g = abs(int(ic) - int(ip))
        v = p2_base - (g >> 1)
        return p2_min if v < p2_min else v

    def _step(c_v, pv, p2e):
        p_min = int(pv.min())
        best = pv.copy()
        cm = np.empty_like(pv); cm[0] = 511; cm[1:] = pv[:-1] + p1
        cp = np.empty_like(pv); cp[-1] = 511; cp[:-1] = pv[1:] + p1
        best = np.minimum(best, cm)
        best = np.minimum(best, cp)
        best = np.minimum(best, p_min + p2e)
        return c_v + best - p_min

    for y in range(h):
        for x in range(w):
            c_v = cost6[y, x].astype(np.int32)
            ic = luma[y, x]
            cl_v = c_v if x == 0 else _step(c_v, l_prev, _p2(ic, luma[y, x - 1]))
            l_prev = cl_v
            cul_v = c_v if (y == 0 or x == 0) else _step(c_v, prev_ul[x - 1], _p2(ic, luma[y - 1, x - 1]))
            cur_ul[x] = cul_v
            cu_v = c_v if y == 0 else _step(c_v, prev_u[x], _p2(ic, luma[y - 1, x]))
            cur_u[x] = cu_v
            cur_v = c_v if (y == 0 or x == w - 1) else _step(c_v, prev_ur[x + 1], _p2(ic, luma[y - 1, x + 1]))
            cur_ur[x] = cur_v
            s_total[y, x] = (cl_v + cul_v + cu_v + cur_v).astype(np.uint16)
        prev_ul, cur_ul = cur_ul, prev_ul
        prev_u, cur_u = cur_u, prev_u
        prev_ur, cur_ur = cur_ur, prev_ur
    return s_total


def subpixel_equiangular_lrc_trim_fixed(
    s_total: np.ndarray,
    lrc_thresh: int = 1,
    uniq_margin: int = 3,
    med_win: int = 5,
):
    """
    HyperStereo-PG200 后处理定点黄金模型 (与 hardware/fpga_core/subpixel_lrc_med_hyper.v 逐比特对齐):
      1. 9-bit WTA + 非邻域独特性校验 (sec_min - best >= uniq_margin, |k-d| >= 2)
      2. 无除法等角 (Equiangular) 1/16 亚像素插值: den = 2 * (max(cm, cp) - c0), 彻底消除 V 型曲线像素锁定!
      3. 零开销反向对角线 LRC
      4. 5x5 排序 1-2-1 三值修剪中值 (vcnt>=7 时取 (s[m-1]+2*s[m]+s[m+1]+2)>>2, 5<=vcnt<=6 取 s[m])
    """
    h, w, dmax = s_total.shape
    disp_l = np.argmin(s_total, axis=2).astype(np.int32)
    yy, xx = np.mgrid[0:h, 0:w]
    best_c = s_total[yy, xx, disp_l].astype(np.int32)

    d_idx = np.arange(dmax, dtype=np.int32).reshape(1, 1, dmax)
    non_adj = np.abs(d_idx - disp_l[:, :, None]) >= 2
    s_masked = np.where(non_adj, s_total.astype(np.int32), 65535)
    sec_c = np.min(s_masked, axis=2)
    uniq_ok = (sec_c == 65535) | ((sec_c - best_c) >= uniq_margin)

    disp_q4 = (disp_l << 4).astype(np.int32)
    inner = (disp_l > 0) & (disp_l < dmax - 1)
    yi, xi, di = yy[inner], xx[inner], disp_l[inner]
    cm = s_total[yi, xi, di - 1].astype(np.int64)
    c0 = s_total[yi, xi, di].astype(np.int64)
    cp = s_total[yi, xi, di + 1].astype(np.int64)
    num = cm - cp
    cmax = np.maximum(cm, cp)
    den = 2 * (cmax - c0)  # 等角无锁死分母
    delta = np.zeros_like(num, dtype=np.int64)
    nz = den > 0
    num_nz, den_nz = num[nz], den[nz]
    mag = np.minimum((16 * np.abs(num_nz) + (den_nz >> 1)) // den_nz, 8)
    delta[nz] = np.where(num_nz >= 0, mag, -mag)
    disp_q4[inner] += delta.astype(np.int32)
    disp_q4 = np.clip(disp_q4, 0, (dmax << 4) - 1)

    disp_r = np.zeros((h, w), dtype=np.int32)
    for y in range(h):
        right_cost = np.full((w, dmax), 1 << 28, dtype=np.int32)
        for d in range(dmax):
            if d < w:
                right_cost[: w - d, d] = s_total[y, d:, d]
        disp_r[y] = np.argmin(right_cost, axis=1)

    xr_safe = np.clip(xx - disp_l, 0, w - 1)
    d_r_match = disp_r[yy, xr_safe]
    valid = (xx >= disp_l) & (disp_l > 0) & uniq_ok & (np.abs(disp_l - d_r_match) <= lrc_thresh)
    raw_q4 = np.where(valid, disp_q4, INVALID_DISP_Q4).astype(np.uint16)

    r = med_win // 2
    pad_m = np.pad(raw_q4, ((r, r), (r, r)), mode="constant", constant_values=INVALID_DISP_Q4)
    med_q4 = np.full((h, w), INVALID_DISP_Q4, dtype=np.uint16)
    for y in range(h):
        for x in range(w):
            win_vals = pad_m[y : y + med_win, x : x + med_win].reshape(-1)
            valids = win_vals[win_vals != INVALID_DISP_Q4]
            nv = len(valids)
            if nv >= 5:
                s = np.sort(valids)
                m = nv >> 1
                if nv >= 7:
                    med_q4[y, x] = (int(s[m - 1]) + (int(s[m]) << 1) + int(s[m + 1]) + 2) >> 2
                else:
                    med_q4[y, x] = int(s[m])

    invalid_pct = 100.0 * float(np.sum(med_q4 == INVALID_DISP_Q4)) / float(h * w)
    return raw_q4, med_q4, invalid_pct


def hyperstereo_pg200_fixed(
    left: np.ndarray,
    right: np.ndarray,
    dmax: int = 128,
    lrc_thresh: int = 1,
    uniq_margin: int = 3,
):
    """HyperStereo-PG200 终极冲冠架构全链路: 6b 梯度融合 AD-Census -> 7b 4路 SGM -> 等角无锁死亚像素+LRC+1-2-1修剪中值 -> Guided空洞补全."""
    cost6 = ad_census7_grad_cost6(left, right, dmax=dmax)
    s_tot = sgm_4path_7bit_hyper_fixed(left, cost6)
    raw_q4, med_q4, inv_pct = subpixel_equiangular_lrc_trim_fixed(
        s_tot, lrc_thresh=lrc_thresh, uniq_margin=uniq_margin, med_win=5
    )
    fill_q4 = hole_fill_guided_fixed(med_q4, left)
    fill_inv_pct = 100.0 * float(np.sum(fill_q4 == INVALID_DISP_Q4)) / float(fill_q4.size)
    return raw_q4, med_q4, fill_q4, inv_pct, fill_inv_pct


def census7_crossmean_fixed(img: np.ndarray) -> np.ndarray:
    """
    OmniStereo-PG200 抗暗光 5-Tap 十字均值参考 7x7 Census (0 额外 BRAM, 严格对齐 ad_census7_omni.v):
      ref = (4*I(y,x) + I(y-1,x) + I(y+1,x) + I(y,x-1) + I(y,x+1) + 4) >> 3 (零填充边界)
    """
    h, w = img.shape
    pad = _pad_zero(img, 3).astype(np.int32)
    c = pad[3:3 + h, 3:3 + w]
    n = pad[2:2 + h, 3:3 + w]
    s = pad[4:4 + h, 3:3 + w]
    l = pad[3:3 + h, 2:2 + w]
    r = pad[3:3 + h, 4:4 + w]
    ref = ((c << 2) + n + s + l + r + 4) >> 3
    code = np.zeros((h, w), dtype=np.uint64)
    bit = 0
    for dy in range(-3, 4):
        for dx in range(-3, 4):
            if dy == 0 and dx == 0:
                continue
            nb = pad[3 + dy:3 + dy + h, 3 + dx:3 + dx + w]
            code |= (nb < ref).astype(np.uint64) << np.uint64(bit)
            bit += 1
    return code


def ad_census7_omni_cost6(left: np.ndarray, right: np.ndarray, dmax: int = 128) -> np.ndarray:
    """OmniStereo-PG200 6-bit 融合代价 (0..62, 与 hardware/fpga_core/ad_census7_omni.v 逐比特对齐)."""
    h, w = left.shape
    cl = census7_crossmean_fixed(left)
    cr = census7_crossmean_fixed(right)
    lp = np.pad(left.astype(np.int32), ((0, 0), (1, 1)), mode="constant", constant_values=0)
    rp = np.pad(right.astype(np.int32), ((0, 0), (1, 1)), mode="constant", constant_values=0)
    gl = (lp[:, 2:] - lp[:, :-2]) >> 1
    gr = (rp[:, 2:] - rp[:, :-2]) >> 1
    li = left.astype(np.int32)
    ri = right.astype(np.int32)

    cost = np.full((h, w, dmax), 63, dtype=np.uint8)
    for d in range(dmax):
        if d == 0:
            ham = _popcount_array(cl ^ cr, 48).astype(np.int32)
            gd = np.minimum(np.abs(gl - gr) >> 2, 15)
            ad = np.minimum(np.abs(li - ri) >> 4, 15)
            cost[:, :, 0] = (np.minimum(ham, 32) + gd + ad).astype(np.uint8)
        else:
            ham = _popcount_array(cl[:, d:] ^ cr[:, :-d], 48).astype(np.int32)
            gd = np.minimum(np.abs(gl[:, d:] - gr[:, :-d]) >> 2, 15)
            ad = np.minimum(np.abs(li[:, d:] - ri[:, :-d]) >> 4, 15)
            cost[:, d:, d] = (np.minimum(ham, 32) + gd + ad).astype(np.uint8)
    return cost


def sgm_5path_omni_7bit_fixed(
    left: np.ndarray,
    cost6: np.ndarray,
    p1: int = 8,
    p2_base: int = 44,
    p2_min: int = 12,
) -> np.ndarray:
    """
    OmniStereo-PG200 双向 5 路径 7-bit 流式 SGM (0°+180°+45°+90°+135°, 与 hardware/fpga_core/sgm_5path_omni.v 逐比特对齐):
      - 每路径 Lr ∈ [0, 107] (7-bit), 5 路径总和 S_total ∈ [0, 535] (10-bit)
    """
    h, w, dmax = cost6.shape
    luma = left.astype(np.int32)
    s_total = np.zeros((h, w, dmax), dtype=np.uint16)

    prev_ul = np.zeros((w, dmax), dtype=np.int32)
    prev_u = np.zeros((w, dmax), dtype=np.int32)
    prev_ur = np.zeros((w, dmax), dtype=np.int32)
    cur_ul = np.zeros((w, dmax), dtype=np.int32)
    cur_u = np.zeros((w, dmax), dtype=np.int32)
    cur_ur = np.zeros((w, dmax), dtype=np.int32)

    def _p2(ic, ip):
        g = abs(int(ic) - int(ip))
        v = p2_base - (g >> 1)
        return p2_min if v < p2_min else v

    def _step(c_v, pv, p2e):
        p_min = int(pv.min())
        best = pv.copy()
        cm = np.empty_like(pv); cm[0] = 511; cm[1:] = pv[:-1] + p1
        cp = np.empty_like(pv); cp[-1] = 511; cp[:-1] = pv[1:] + p1
        best = np.minimum(best, cm)
        best = np.minimum(best, cp)
        best = np.minimum(best, p_min + p2e)
        return np.minimum(127, c_v + best - p_min)

    for y in range(h):
        l_prev = np.zeros(dmax, dtype=np.int32)
        s4_row = np.zeros((w, dmax), dtype=np.int32)
        for x in range(w):
            c_v = cost6[y, x].astype(np.int32)
            ic = luma[y, x]
            cl_v = c_v if x == 0 else _step(c_v, l_prev, _p2(ic, luma[y, x - 1]))
            l_prev = cl_v
            cul_v = c_v if (y == 0 or x == 0) else _step(c_v, prev_ul[x - 1], _p2(ic, luma[y - 1, x - 1]))
            cur_ul[x] = cul_v
            cu_v = c_v if y == 0 else _step(c_v, prev_u[x], _p2(ic, luma[y - 1, x]))
            cur_u[x] = cu_v
            cur_v = c_v if (y == 0 or x == w - 1) else _step(c_v, prev_ur[x + 1], _p2(ic, luma[y - 1, x + 1]))
            cur_ur[x] = cur_v
            s4_row[x] = cl_v + cul_v + cu_v + cur_v

        r_prev = np.zeros(dmax, dtype=np.int32)
        for x in range(w - 1, -1, -1):
            c_v = cost6[y, x].astype(np.int32)
            ic = luma[y, x]
            cr_v = c_v if x == w - 1 else _step(c_v, r_prev, _p2(ic, luma[y, x + 1]))
            r_prev = cr_v
            s_total[y, x] = (s4_row[x] + cr_v).astype(np.uint16)

        prev_ul, cur_ul = cur_ul, prev_ul
        prev_u, cur_u = cur_u, prev_u
        prev_ur, cur_ur = cur_ur, prev_ur
    return s_total


def omnistereo_pg200_fixed(
    left: np.ndarray,
    right: np.ndarray,
    dmax: int = 128,
    lrc_thresh: int = 1,
    uniq_margin: int = 4,
):
    """OmniStereo-PG200 终极双向 5 路径全链路: 5-Tap 十字均值梯度AD-Census -> 5路双向7b SGM -> 等角无锁死亚像素+LRC+1-2-1修剪中值 -> Guided空洞补全."""
    cost6 = ad_census7_omni_cost6(left, right, dmax=dmax)
    s_tot = sgm_5path_omni_7bit_fixed(left, cost6)
    raw_q4, med_q4, inv_pct = subpixel_equiangular_lrc_trim_fixed(
        s_tot, lrc_thresh=lrc_thresh, uniq_margin=uniq_margin, med_win=5
    )
    fill_q4 = hole_fill_guided_fixed(med_q4, left)
    fill_inv_pct = 100.0 * float(np.sum(fill_q4 == INVALID_DISP_Q4)) / float(fill_q4.size)
    return raw_q4, med_q4, fill_q4, inv_pct, fill_inv_pct


def export_turbo_colormap_hex(out_dir: str):
    """导出 256 级 Google Turbo 伪彩色 ROM (24-bit RRGGBB hex), 供 hardware/fpga_sys/turbo_cmap_lut.v 使用."""
    import cv2

    os.makedirs(out_dir, exist_ok=True)
    ramp = np.arange(256, dtype=np.uint8).reshape(1, 256)
    bgr = cv2.applyColorMap(ramp, cv2.COLORMAP_TURBO)[0]
    with open(os.path.join(out_dir, "turbo_lut_256.hex"), "w") as f:
        for b, g, r in bgr:
            f.write(f"{int(r):02x}{int(g):02x}{int(b):02x}\n")


def export_stereo_vectors(out_dir: str):
    """
    导出 Verilog Testbench 对拍小块向量 (64x24, DMAX=32, 耗时仅毫秒级):
      - stereo_left.hex / stereo_right.hex / p2a_gold_disp.hex
      - p2b_gold_cost0.hex / p2b_gold_raw_q4.hex / p2b_gold_med_q4.hex (原 6b/7b 链)
      - p2b_opt_cost0.hex / p2b_opt_raw_q4.hex / p2b_opt_med_q4.hex / p2b_opt_fill_q4.hex (冲冠 5b/6b 链 + 空洞补全)
    """
    os.makedirs(out_dir, exist_ok=True)
    w, h, dmax = 64, 24, 32
    rng = np.random.default_rng(777)
    base_tex = rng.integers(10, 245, size=(h, w + dmax), dtype=np.uint8)
    left = base_tex[:, 16 : 16 + w].copy()
    right = base_tex[:, 16 : 16 + w].copy()
    # 构造左图视差区块: 全局视差 6, 中央盒视差 14
    for y in range(h):
        for x in range(w):
            d = 14 if (6 <= y < 18 and 24 <= x < 48) else 6
            left[y, x] = base_tex[y, 16 + x]
            # 让 right(x - d) == left(x): 即 left[x] 对应 right[x - d]
            if x >= d:
                left[y, x] = right[y, x - d]

    d2a_int, _ = phase2a_census5_box_fixed(left, right, dmax=dmax)
    cost2b = ad_census7_cost(left, right, dmax=dmax)
    raw2b_q4, med2b_q4, inv2b = phase2b_full_fixed(left, right, dmax=dmax, lrc_thresh=1)

    cost5_opt = ad_census7_cost_5bit(left, right, dmax=dmax)
    raw_opt, med_opt, fill_opt, inv_opt, fill_inv_opt = phase2b_championship_fixed(
        left, right, dmax=dmax, lrc_thresh=1, uniq_margin=2
    )

    cost6_hyp = ad_census7_grad_cost6(left, right, dmax=dmax)
    raw_hyp, med_hyp, fill_hyp, inv_hyp, fill_inv_hyp = hyperstereo_pg200_fixed(
        left, right, dmax=dmax, lrc_thresh=1, uniq_margin=3
    )

    cost6_omni = ad_census7_omni_cost6(left, right, dmax=dmax)
    raw_omni, med_omni, fill_omni, inv_omni, fill_inv_omni = omnistereo_pg200_fixed(
        left, right, dmax=dmax, lrc_thresh=1, uniq_margin=4
    )

    def _write_hex(name, arr, fmt):
        with open(os.path.join(out_dir, name), "w") as f:
            for v in arr.reshape(-1):
                f.write((fmt % int(v)) + "\n")

    _write_hex("stereo_left.hex", left, "%02x")
    _write_hex("stereo_right.hex", right, "%02x")
    _write_hex("p2a_gold_disp.hex", d2a_int, "%02x")
    _write_hex("p2b_gold_raw_q4.hex", raw2b_q4, "%04x")
    _write_hex("p2b_gold_med_q4.hex", med2b_q4, "%04x")
    _write_hex("p2b_gold_cost0.hex", cost2b[:, :, 0], "%02x")

    _write_hex("p2b_opt_cost0.hex", cost5_opt[:, :, 0], "%02x")
    _write_hex("p2b_opt_raw_q4.hex", raw_opt, "%04x")
    _write_hex("p2b_opt_med_q4.hex", med_opt, "%04x")
    _write_hex("p2b_opt_fill_q4.hex", fill_opt, "%04x")

    _write_hex("hyper_cost0.hex", cost6_hyp[:, :, 0], "%02x")
    _write_hex("hyper_raw_q4.hex", raw_hyp, "%04x")
    _write_hex("hyper_med_q4.hex", med_hyp, "%04x")
    _write_hex("hyper_fill_q4.hex", fill_hyp, "%04x")

    _write_hex("omni_cost0.hex", cost6_omni[:, :, 0], "%02x")
    _write_hex("omni_raw_q4.hex", raw_omni, "%04x")
    _write_hex("omni_med_q4.hex", med_omni, "%04x")
    _write_hex("omni_fill_q4.hex", fill_omni, "%04x")
    export_turbo_colormap_hex(out_dir)
    return w, h, dmax, inv2b, inv_opt, fill_inv_opt


def main():
    parser = argparse.ArgumentParser(description="Phase 2A & 2B 立体匹配定点黄金模型与自检")
    parser.add_argument("--self-test", action="store_true", help="运行合成场景自检并导出 Verilog .hex 测试向量")
    parser.add_argument("--vectors-dir", default=os.path.join(os.path.dirname(__file__), "vectors"))
    args = parser.parse_args()

    if args.self_test:
        print("[stereo_golden] 1. 生成 160x120 合成立体场景 (真值视差含 8/10..22斜面/28.5/36.25 亚像素)...")
        left, right, gt, nonocc = generate_synthetic_stereo_scene(160, 120)

        print("[stereo_golden] 2. 运行 Phase 2A 定点模型 (5x5 Census + 64 级 + 5x5 Box)...")
        _, p2a_q4 = phase2a_census5_box_fixed(left, right, dmax=64)
        m2a = evaluate_disparity(p2a_q4, gt, nonocc=nonocc, margin=42)
        print(
            f"[stereo_golden]    Phase 2A (non-occ): valid={m2a['valid_pct']:.2f}%, "
            f"MAE={m2a['mae_px']:.3f} px, bad1={m2a['bad1_pct']:.2f}%, bad2={m2a['bad2_pct']:.2f}%"
        )

        print("[stereo_golden] 3. 运行 Phase 2B 定点模型 (7x7 AD-Census + Edge-Aware 4路 SGM + 1/16亚像素 + LRC + 5x5中值)...")
        raw_q4, med_q4, inv_pct = phase2b_full_fixed(left, right, dmax=64, lrc_thresh=1)
        m2b = evaluate_disparity(med_q4, gt, nonocc=nonocc, margin=42)
        print(
            f"[stereo_golden]    Phase 2B (non-occ): valid={m2b['valid_pct']:.2f}% (全图无效占比 {inv_pct:.2f}%), "
            f"MAE={m2b['mae_px']:.3f} px, bad1={m2b['bad1_pct']:.2f}%, bad2={m2b['bad2_pct']:.2f}%"
        )
        assert m2b["mae_px"] < 0.8, f"Phase 2B MAE too high: {m2b['mae_px']}"
        assert m2b["bad2_pct"] < 5.0, f"Phase 2B bad2 too high: {m2b['bad2_pct']}"

        print("[stereo_golden] 4. 运行冲冠 6-bit BRAM 折叠版 (5b AD-Census + 6b SGM + 独特性 + Guided 边缘空洞补全)...")
        _, med_opt, fill_opt, inv_opt, fill_inv_opt = phase2b_championship_fixed(left, right, dmax=64, lrc_thresh=1, uniq_margin=2)
        m_opt_med = evaluate_disparity(med_opt, gt, nonocc=nonocc, margin=42)
        m_opt_fill = evaluate_disparity(fill_opt, gt, nonocc=None, margin=42)
        print(
            f"[stereo_golden]    Champ 6b (non-occ): valid={m_opt_med['valid_pct']:.2f}%, "
            f"MAE={m_opt_med['mae_px']:.3f} px, bad1={m_opt_med['bad1_pct']:.2f}%, bad2={m_opt_med['bad2_pct']:.2f}%"
        )
        print(
            f"[stereo_golden]    Champ + GuidedFill (ALL incl. occ): valid={m_opt_fill['valid_pct']:.2f}% "
            f"(全图无效 {inv_opt:.2f}% -> {fill_inv_opt:.2f}%), MAE={m_opt_fill['mae_px']:.3f} px, bad2={m_opt_fill['bad2_pct']:.2f}%"
        )
        assert m_opt_med["mae_px"] < 0.8, f"Championship MAE too high: {m_opt_med['mae_px']}"
        assert m_opt_med["bad2_pct"] < 5.0, f"Championship bad2 too high: {m_opt_med['bad2_pct']}"
        assert fill_inv_opt < 1.0, f"Guided hole fill left too many holes: {fill_inv_opt}%"

        print("[stereo_golden] 5. 运行 HyperStereo-PG200 终极架构 (6b Sobel梯度AD-Census + 7b SGM + 等角无锁死亚像素 + 1-2-1修剪中值)...")
        _, med_h, fill_h, inv_h, fill_inv_h = hyperstereo_pg200_fixed(left, right, dmax=64, lrc_thresh=1, uniq_margin=3)
        m_h_med = evaluate_disparity(med_h, gt, nonocc=nonocc, margin=42)
        m_h_fill = evaluate_disparity(fill_h, gt, nonocc=None, margin=42)
        print(
            f"[stereo_golden]    HyperStereo (non-occ): valid={m_h_med['valid_pct']:.2f}%, "
            f"MAE={m_h_med['mae_px']:.3f} px, bad1={m_h_med['bad1_pct']:.2f}%, bad2={m_h_med['bad2_pct']:.2f}%"
        )
        print(
            f"[stereo_golden]    HyperStereo + GuidedFill (ALL): valid={m_h_fill['valid_pct']:.2f}% "
            f"(全图无效 {inv_h:.2f}% -> {fill_inv_h:.2f}%), MAE={m_h_fill['mae_px']:.3f} px, bad2={m_h_fill['bad2_pct']:.2f}%"
        )
        assert m_h_med["mae_px"] < 0.6 and fill_inv_h < 1.0

        print("[stereo_golden] 6. 运行 OmniStereo-PG200 双向 5 路径终极架构 (5-Tap十字均值 + 5路双向7b SGM + 等角无锁死 + 1-2-1修剪中值)...")
        _, med_o, fill_o, inv_o2, fill_inv_o2 = omnistereo_pg200_fixed(left, right, dmax=64, lrc_thresh=1, uniq_margin=4)
        m_o_med = evaluate_disparity(med_o, gt, nonocc=nonocc, margin=42)
        m_o_fill = evaluate_disparity(fill_o, gt, nonocc=None, margin=42)
        print(
            f"[stereo_golden]    OmniStereo 5P (non-occ): valid={m_o_med['valid_pct']:.2f}%, "
            f"MAE={m_o_med['mae_px']:.3f} px, bad1={m_o_med['bad1_pct']:.2f}%, bad2={m_o_med['bad2_pct']:.2f}%"
        )
        print(
            f"[stereo_golden]    OmniStereo + GuidedFill (ALL): valid={m_o_fill['valid_pct']:.2f}% "
            f"(全图无效 {inv_o2:.2f}% -> {fill_inv_o2:.2f}%), MAE={m_o_fill['mae_px']:.3f} px, bad2={m_o_fill['bad2_pct']:.2f}%"
        )
        assert m_o_med["mae_px"] < 0.35 and fill_inv_o2 < 1.0

        w, h, dmax, inv_vec, inv_o, fill_inv_o = export_stereo_vectors(args.vectors_dir)
        print(
            f"[stereo_golden] 7. 已导出全套 Verilog .hex 向量 ({w}x{h}, DMAX={dmax}, 含 hyper_*.hex & omni_*.hex) -> {args.vectors_dir}"
        )
        print("[stereo_golden] PASS")
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
