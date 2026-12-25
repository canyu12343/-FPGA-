#!/usr/bin/env python3
"""
generate_chessboard.py — 生成标定用 9x6 内角点（10x7 格）高对比度棋盘格图
默认输出两张：
  - chessboard_9x6_A4.png     (适合 A4 打印贴硬纸板，白底留白充足)
  - chessboard_9x6_screen.png (适合 iPad/平板/显示器防反光展示，灰白对比 225/18)
注意：实际使用时务必用直尺/游标卡尺量出打印或屏幕上单个黑白格的实际边长 (mm)！
"""
import site
import sys
from pathlib import Path

if site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())

import cv2
import numpy as np


def make_chessboard(cols_sq: int = 10, rows_sq: int = 7, sq_px: int = 180, margin_px: int = 180,
                    hi_val: int = 245, lo_val: int = 10) -> np.ndarray:
    w = cols_sq * sq_px + 2 * margin_px
    h = rows_sq * sq_px + 2 * margin_px
    img = np.full((h, w), hi_val, dtype=np.uint8)
    for r in range(rows_sq):
        for c in range(cols_sq):
            if (r + c) % 2 == 0:
                y0 = margin_px + r * sq_px
                x0 = margin_px + c * sq_px
                img[y0 : y0 + sq_px, x0 : x0 + sq_px] = lo_val
    return img


def main():
    out_dir = Path(__file__).resolve().parent
    # A4 横向 (297x210 mm @ ~10 px/mm = 2970x2100)，每格 240 px (~24 mm 打印尺寸)
    a4 = make_chessboard(10, 7, sq_px=240, margin_px=210, hi_val=250, lo_val=8)
    cv2.putText(a4, "9x6 Inner Corners (10x7 Squares) - Measure square_mm with ruler after printing!",
                (210, a4.shape[0] - 75), cv2.FONT_HERSHEY_SIMPLEX, 1.3, 60, 3, cv2.LINE_AA)
    cv2.imwrite(str(out_dir / "chessboard_9x6_A4.png"), a4)

    # 平板/屏幕防过曝版 (1920x1200)
    scr = make_chessboard(10, 7, sq_px=130, margin_px=145, hi_val=225, lo_val=15)
    cv2.imwrite(str(out_dir / "chessboard_9x6_screen.png"), scr)
    print(f"[OK] Generated A4 ({a4.shape[1]}x{a4.shape[0]}) and screen ({scr.shape[1]}x{scr.shape[0]}) in {out_dir}")


if __name__ == "__main__":
    main()
