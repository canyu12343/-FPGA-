#!/usr/bin/env python3
"""
uart_viewer.py — 成员 C: Phase 0 串口盲测 .bin 解码与健康检查工具

支持解析 `01_code/sim/capture_raw.ps1` 捕获的串口原始日志:
  - 统计 `RESULT=PASS` / `RESULT=FAIL` 次数、`cam frames`、`sync_err`、`matcher self-test`；
  - 自动提取 `THUMB-CAM1` / `THUMB-CAM2` / `THUMB-DISP` (80×60 2-hex-digit 缩略图)；
  - 检查 `THUMB-DISP` 中视差 `> 31` (`0xFF` FIFO 丢拍伪影) 的像素个数与分布；
  - 导出放大对比 PNG 与伪彩色视差图至指定输出目录。
"""

import argparse
import os
import re
import numpy as np
import cv2


def _parse_thumb_block(text: str, marker: str, width: int = 80, height: int = 60):
    idx = text.find(marker)
    if idx < 0:
        return None
    after = text[idx + len(marker) :]
    # 跳过标题行首的换行
    after = after.lstrip("\r\n ")
    hex_chars = []
    need_chars = width * height * 2
    for line in after.splitlines():
        s = line.strip()
        if not s:
            continue
        if not re.fullmatch(r"[0-9a-fA-F]+", s):
            break
        hex_chars.append(s)
        if sum(len(c) for c in hex_chars) >= need_chars:
            break
    joined = "".join(hex_chars)[:need_chars]
    if len(joined) < need_chars:
        return None
    arr = np.fromiter((int(joined[i : i + 2], 16) for i in range(0, need_chars, 2)), dtype=np.uint8)
    return arr.reshape((height, width))


def analyze_uart_log(bin_path: str, out_dir: str = None, scale: int = 6):
    with open(bin_path, "rb") as f:
        raw = f.read()
    text = raw.decode("latin1", errors="ignore")

    passes = len(re.findall(r"RESULT=PASS", text))
    fails = len(re.findall(r"RESULT=FAIL", text))
    cam_lines = re.findall(r"cam frames\s*:\s*([^\r\n]+)", text)
    matcher_lines = re.findall(r"matcher self-test:\s*([^\r\n]+)", text)
    sccb_lines = re.findall(r"bring-up:\s*([^\r\n]+)", text)

    cam1 = _parse_thumb_block(text, "THUMB-CAM1")
    cam2 = _parse_thumb_block(text, "THUMB-CAM2")
    disp = _parse_thumb_block(text, "THUMB-DISP")

    summary = {
        "bytes": len(raw),
        "result_pass": passes,
        "result_fail": fails,
        "last_sccb": sccb_lines[-1] if sccb_lines else None,
        "last_cam_frames": cam_lines[-1] if cam_lines else None,
        "last_matcher_test": matcher_lines[-1] if matcher_lines else None,
        "cam1_present": cam1 is not None,
        "cam2_present": cam2 is not None,
        "disp_present": disp is not None,
        "disp_gt31_count": None,
    }

    if out_dir:
        os.makedirs(out_dir, exist_ok=True)

    panels = []
    if cam1 is not None:
        summary["cam1_stats"] = (int(cam1.min()), int(cam1.max()), round(float(cam1.mean()), 2))
        if out_dir:
            big1 = cv2.resize(cam1, (80 * scale, 60 * scale), interpolation=cv2.INTER_NEAREST)
            cv2.imwrite(os.path.join(out_dir, "uart_cam1.png"), big1)
            panels.append(cv2.cvtColor(big1, cv2.COLOR_GRAY2BGR))

    if cam2 is not None:
        summary["cam2_stats"] = (int(cam2.min()), int(cam2.max()), round(float(cam2.mean()), 2))
        if out_dir:
            big2 = cv2.resize(cam2, (80 * scale, 60 * scale), interpolation=cv2.INTER_NEAREST)
            cv2.imwrite(os.path.join(out_dir, "uart_cam2.png"), big2)
            panels.append(cv2.cvtColor(big2, cv2.COLOR_GRAY2BGR))

    if disp is not None:
        gt31 = int(np.sum(disp > 31))
        summary["disp_gt31_count"] = gt31
        summary["disp_valid_stats"] = (
            int(disp[disp <= 31].min()) if np.any(disp <= 31) else -1,
            int(disp[disp <= 31].max()) if np.any(disp <= 31) else -1,
            round(float(disp[disp <= 31].mean()), 2) if np.any(disp <= 31) else -1.0,
        )
        if out_dir:
            # 将 [0..31] 映射为 Turbo 伪彩色, 异常 >31 标为亮洋红以便一眼排错
            norm = np.clip(disp.astype(np.float32) * (255.0 / 31.0), 0, 255).astype(np.uint8)
            color = cv2.applyColorMap(norm, cv2.COLORMAP_TURBO)
            color[disp > 31] = (255, 0, 255)
            big_d = cv2.resize(color, (80 * scale, 60 * scale), interpolation=cv2.INTER_NEAREST)
            cv2.imwrite(os.path.join(out_dir, "uart_disp_color.png"), big_d)
            panels.append(big_d)

    if out_dir and len(panels) >= 2:
        combo = np.hstack(panels)
        cv2.imwrite(os.path.join(out_dir, "uart_side_by_side.png"), combo)

    return summary


def main():
    parser = argparse.ArgumentParser(description="解码 01_code 串口捕获 .bin 并生成健康检查报告")
    parser.add_argument("bin_file", help="capture_raw.ps1 捕获的 .bin 路径")
    parser.add_argument("--out-dir", default=os.path.join(os.path.dirname(__file__), "uart_out"))
    parser.add_argument("--require-clean-disp", action="store_true", help="要求 DISP 无 >31 丢拍像素且无 FAIL")
    args = parser.parse_args()

    s = analyze_uart_log(args.bin_file, args.out_dir)
    print(f"[uart_viewer] file={args.bin_file} ({s['bytes']} bytes)")
    print(f"[uart_viewer] PASS={s['result_pass']}  FAIL={s['result_fail']}")
    if s["last_sccb"]:
        print(f"[uart_viewer] SCCB : {s['last_sccb']}")
    if s["last_cam_frames"]:
        print(f"[uart_viewer] CAM  : {s['last_cam_frames']}")
    if s["last_matcher_test"]:
        print(f"[uart_viewer] MATCH: {s['last_matcher_test']}")
    if s["cam1_present"]:
        print(f"[uart_viewer] CAM1 : min/max/mean = {s['cam1_stats']}")
    if s["disp_present"]:
        print(f"[uart_viewer] DISP : valid min/max/mean = {s['disp_valid_stats']}, overflow(>31) pixels = {s['disp_gt31_count']}/4800")

    if args.require_clean_disp:
        assert s["result_pass"] > 0 and s["result_fail"] == 0, "Board run had FAIL or zero PASS"
        if s["disp_present"]:
            assert s["disp_gt31_count"] == 0, f"Found {s['disp_gt31_count']} overflow (>31) pixels in THUMB-DISP"
        print("[uart_viewer] CLEAN-CHECK PASS")


if __name__ == "__main__":
    main()
