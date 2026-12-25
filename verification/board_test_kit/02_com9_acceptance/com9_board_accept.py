#!/usr/bin/env python3
"""
com9_board_accept.py — 盘古 200 双目 OV5640 COM9 实板基础验收脚本

自动验证并记录：
  1. CRC-16/CCITT 通信完整性（0 错包）
  2. 硬件 180° 正像标志 (flip_hw) + 双目曝光联锁 (ae_locked) + cam1_ok/cam2_ok
  3. 真实双目帧同步偏差 (skew_ms, cam1_frames - cam2_frames)
  4. 左右目亮度一致性 (|meanL - meanR|) 与 8 帧静态时域噪声 (temporal std)
  5. 导出双目并排检查图 sample_pair_sidebyside.png 与结构化报告 com9_acceptance_report.json
"""
import argparse
import json
import site
import sys
import time
from pathlib import Path

import numpy as np
if site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())
import cv2

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "software/host_pc"))
import dual_ov5640_serial as dos


def main():
    ap = argparse.ArgumentParser(description="盘古 200 COM9 双目实板验收")
    ap.add_argument("--port", default="COM9", help="串口号，默认 COM9")
    ap.add_argument("--baud", type=int, default=921600, help="波特率，默认 921600")
    ap.add_argument("--frames", type=int, default=20, help="抓取帧数，默认 20")
    ap.add_argument("--timeout", type=float, default=30.0, help="总超时秒数")
    ap.add_argument("--tag", default="normal", help="测试标签（如 normal / right_eye_unplugged）")
    ap.add_argument("--out-dir", default=str(ROOT / "verification/board_test_kit" / "results" / "02_com9_acceptance"))
    args = ap.parse_args()

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    print(f"[COM9-ACCEPT] Opening {args.port} @ {args.baud} (target {args.frames} frames, tag={args.tag})...", flush=True)
    ser = dos.Win32Serial(args.port, args.baud, timeout_ms=200)
    parser = dos.DualOV5640Parser()
    captured = []
    t0 = time.monotonic()

    try:
        while len(captured) < args.frames and (time.monotonic() - t0) < args.timeout:
            chunk = ser.read(16384)
            if not chunk:
                continue
            for fr in parser.feed(chunk):
                captured.append(fr)
                print(
                    f"  [F{len(captured):02d}/{args.frames}] fid={fr['frame_id']} "
                    f"c1_ok={int(fr['cam1_ok'])} c2_ok={int(fr['cam2_ok'])} "
                    f"ae_lk={int(fr['ae_locked'])} flip_hw={int(fr['flip_hw'])} "
                    f"skew={fr['skew_ms']:.1f}ms c1={fr['cam1_frames']} c2={fr['cam2_frames']} "
                    f"meanL={fr['cam1'].mean():.1f} meanR={fr['cam2'].mean():.1f}",
                    flush=True,
                )
                if len(captured) >= args.frames:
                    break
    finally:
        ser.close()

    elapsed = max(time.monotonic() - t0, 1e-6)
    if not captured:
        rep = {
            "status": "FAIL_NO_FRAMES",
            "tag": args.tag,
            "port": args.port,
            "baud": args.baud,
            "elapsed_s": round(elapsed, 2),
            "crc_errors": parser.crc_errors,
            "note": "未收到任何完整帧，请检查板卡是否已烧录 live_uart_v5 且未被其他串口程序占用。",
        }
        p_json = out_dir / f"com9_acceptance_{args.tag}.json"
        p_json.write_text(json.dumps(rep, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"[FAIL] 未收到任何帧！报告已写入: {p_json}")
        sys.exit(1)

    c1_stack = np.stack([f["cam1"].astype(np.float32) for f in captured], axis=0)
    c2_stack = np.stack([f["cam2"].astype(np.float32) for f in captured], axis=0)
    n_stat = min(8, len(captured))
    noise_l = float(np.mean(np.std(c1_stack[-n_stat:], axis=0))) if n_stat >= 2 else -1.0
    noise_r = float(np.mean(np.std(c2_stack[-n_stat:], axis=0))) if n_stat >= 2 else -1.0
    mean_l = float(c1_stack.mean())
    mean_r = float(c2_stack.mean())
    luma_diff = abs(mean_l - mean_r)
    skews = [float(f["skew_ms"]) for f in captured]
    fdiffs = [int(f["cam1_frames"]) - int(f["cam2_frames"]) for f in captured]
    last = captured[-1]

    # Save visual check PNG (side-by-side + 8-frame mean)
    side = np.hstack([last["cam1"], last["cam2"]])
    side_bgr = cv2.cvtColor(side, cv2.COLOR_GRAY2BGR)
    cv2.putText(side_bgr, f"CAM1 flip={int(last['flip_hw'])} mean={mean_l:.1f}", (4, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 0), 1)
    cv2.putText(side_bgr, f"CAM2 ae_lk={int(last['ae_locked'])} mean={mean_r:.1f}", (164, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 255), 1)
    png_path = out_dir / f"sample_pair_{args.tag}.png"
    cv2.imwrite(str(png_path), side_bgr)
    cv2.imwrite(str(out_dir / f"cam1_mean8_{args.tag}.png"), np.clip(np.rint(c1_stack[-n_stat:].mean(axis=0)), 0, 255).astype(np.uint8))
    cv2.imwrite(str(out_dir / f"cam2_mean8_{args.tag}.png"), np.clip(np.rint(c2_stack[-n_stat:].mean(axis=0)), 0, 255).astype(np.uint8))

    all_ok = (
        parser.crc_errors == 0
        and all(f["cam1_ok"] and f["cam2_ok"] for f in captured)
        and all(f["flip_hw"] for f in captured)
        and all(f["ae_locked"] for f in captured)
    )
    rep = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "tag": args.tag,
        "status": "PASS" if all_ok else "CHECK_FLAGS",
        "port": args.port,
        "baud": args.baud,
        "frames_captured": len(captured),
        "fps_measured": round(len(captured) / elapsed, 3),
        "crc_errors": int(parser.crc_errors),
        "cam1_ok_all": all(f["cam1_ok"] for f in captured),
        "cam2_ok_all": all(f["cam2_ok"] for f in captured),
        "ae_locked_all": all(f["ae_locked"] for f in captured),
        "flip_hw_all": all(f["flip_hw"] for f in captured),
        "mean_luma_cam1": round(mean_l, 3),
        "mean_luma_cam2": round(mean_r, 3),
        "abs_luma_diff_lr": round(luma_diff, 3),
        "static_temporal_std_cam1": round(noise_l, 4),
        "static_temporal_std_cam2": round(noise_r, 4),
        "skew_ms_median": round(float(np.median(skews)), 2),
        "skew_ms_max": round(float(np.max(skews)), 2),
        "frame_cnt_diff_range": [min(fdiffs), max(fdiffs)],
        "sample_png": str(png_path),
    }
    p_json = out_dir / f"com9_acceptance_{args.tag}.json"
    p_json.write_text(json.dumps(rep, indent=2, ensure_ascii=False), encoding="utf-8")
    print("\n=== COM9 ACCEPTANCE SUMMARY ===")
    print(json.dumps(rep, indent=2, ensure_ascii=False))
    print(f"已保存报告: {p_json}")
    print(f"请打开核对正像图片: {png_path}")


if __name__ == "__main__":
    main()
