#!/usr/bin/env python3
"""
capture_real_box.py — 四距离实物纸箱 8 帧静态双目拍摄工具

按提示输入距离(mm)、光照(normal/bright/lowlight)、卷尺实测 L/W/H(mm)，
连续抓取 8 帧静止双目图并保存原始 8 帧 + 8 帧静态融合均值图 + meta.json，
供后续单帧 vs 8 帧融合真机三维尺寸验收。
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
    ap = argparse.ArgumentParser(description="实物纸箱四距离 8 帧双目拍摄工具")
    ap.add_argument("--port", default="COM9")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--n-frames", type=int, default=8, help="每次静态抓拍帧数，默认 8")
    ap.add_argument("--out-dir", default=str(ROOT / "verification/board_test_kit" / "results" / "04_real_boxes"))
    args = ap.parse_args()

    out_root = Path(args.out_dir)
    out_root.mkdir(parents=True, exist_ok=True)
    ser = dos.Win32Serial(args.port, args.baud, timeout_ms=200)
    parser = dos.DualOV5640Parser()

    print(f"[BOX-CAP] 已连接 {args.port}@{args.baud} | 每次拍摄将自动连续采集 {args.n_frames} 帧静止双目图")
    try:
        case_idx = 0
        while True:
            dist_s = input("\n输入距离 mm (宿舍桌面先测 350/500/650 即可，输入 q 退出) > ").strip()
            if dist_s.lower() == "q":
                break
            dist_clean = dist_s.lower().replace("mm", "").strip()
            try:
                if dist_clean.endswith("cm"):
                    dist_val = float(dist_clean[:-2].strip()) * 10.0
                else:
                    dist_val = float(dist_clean)
                dist_tag = str(int(round(dist_val)))
            except ValueError:
                print(f"[WARN] 距离格式无效 '{dist_s}'（请输入数字如 500 或 50cm），重试。")
                continue

            light = input("光照条件 (normal / bright / lowlight，回车默认 normal) > ").strip() or "normal"
            lwh_raw = input("卷尺实测纸箱 L W H (mm，空格或逗号分隔，如 125 45 80) > ").strip()
            lwh = lwh_raw.replace(",", " ").replace("，", " ").split()
            try:
                if len(lwh) != 3:
                    raise ValueError("need 3 numbers")
                gt_l, gt_w, gt_h = [float(x) for x in lwh]
            except ValueError:
                print(f"[WARN] 尺寸格式无效 '{lwh_raw}'（请输入 3 个数字如 125 45 80），重试。")
                continue
            note = input("备注（如 yaw角度/物体名称，可留空）> ").strip()
            input("摆稳纸箱并保持静止，按 [Enter] 开始 8 帧连拍...")

            # 清空串口旧缓冲 (同时清 Win32 内核串口队列)
            parser.buf.clear()
            if getattr(ser, "handle", None):
                dos._k32.PurgeComm(ser.handle, dos.PURGE_RXCLEAR)
            parser.buf.clear()
            frames = []
            t0 = time.monotonic()
            while len(frames) < args.n_frames and (time.monotonic() - t0) < 15.0:
                chunk = ser.read(16384)
                if not chunk:
                    continue
                for fr in parser.feed(chunk):
                    frames.append(fr)
                    print(f"  抓拍 {len(frames)}/{args.n_frames} fid={fr['frame_id']} skew={fr['skew_ms']:.1f}ms")
                    if len(frames) >= args.n_frames:
                        break

            if len(frames) < args.n_frames:
                print(f"[WARN] 仅抓拍到 {len(frames)} 帧，请重试。")
                continue

            ts = time.strftime("%H%M%S")
            cdir = out_root / f"case{case_idx:02d}_z{dist_tag}_{light}_{ts}"
            cdir.mkdir(parents=True, exist_ok=True)
            l_stack = np.stack([f["cam1"] for f in frames], axis=0)
            r_stack = np.stack([f["cam2"] for f in frames], axis=0)
            l_mean = np.clip(np.rint(l_stack.astype(np.float32).mean(axis=0)), 0, 255).astype(np.uint8)
            r_mean = np.clip(np.rint(r_stack.astype(np.float32).mean(axis=0)), 0, 255).astype(np.uint8)

            for k in range(args.n_frames):
                cv2.imwrite(str(cdir / f"L_{k:02d}.png"), l_stack[k])
                cv2.imwrite(str(cdir / f"R_{k:02d}.png"), r_stack[k])
            cv2.imwrite(str(cdir / "L_mean8.png"), l_mean)
            cv2.imwrite(str(cdir / "R_mean8.png"), r_mean)
            cv2.imwrite(str(cdir / "preview_sidebyside.png"), np.hstack([l_mean, r_mean]))

            meta = {
                "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                "dist_mm_nominal": float(dist_val),
                "light": light,
                "ruler_gt_mm": {"L": gt_l, "W": gt_w, "H": gt_h},
                "note": note,
                "n_frames": args.n_frames,
                "crc_errors": int(parser.crc_errors),
                "ae_locked_all": all(f["ae_locked"] for f in frames),
                "flip_hw_all": all(f["flip_hw"] for f in frames),
                "skew_ms_median": round(float(np.median([f["skew_ms"] for f in frames])), 2),
                "mean_luma_L": round(float(l_mean.mean()), 2),
                "mean_luma_R": round(float(r_mean.mean()), 2),
            }
            (cdir / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
            print(f"[SAVED] 已保存至 {cdir}")
            case_idx += 1
    finally:
        ser.close()


if __name__ == "__main__":
    main()
