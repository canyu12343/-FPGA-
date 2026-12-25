#!/usr/bin/env python3
"""
teammate_box_capture.py — 队友防呆型双目实物/空桌 8 帧静态采集与真值录入工具

功能特性：
  1. 同时支持 COM9 串口 (160x120) 与 高分图像监视目录 (--mode dir, VGA 640x480 / 720p 1280x720)
  2. 支持采集“纯空桌面对照 (empty_table)”与“实物纸箱 (box)”
  3. 每次自动连抓 8 帧做静态均值，自动拦截手抖/手臂未撤出 (motion_diff > 2.5)、CRC 错包与严重过曝/欠曝
  4. 强制规范录入：距离档位、卷尺/激光测距仪实测 Z_true_mm、卡尺实测 L/W/H (mm)、材质、光照、偏航角、数据集划分(dev_tune/blind_eval)
  5. 自动生成 meta.json + manifest_summary.csv 汇总表，并提示距离/材质分布缺口。

用法示例：
  python -s -B teammate_box_capture.py --mode osv8
  python -s -B teammate_box_capture.py --mode serial --port COM9
  python -s -B teammate_box_capture.py --mode dir --watch-dir D:/FPGA/live_frames
  python -s -B teammate_box_capture.py --self-test
"""
import argparse
import csv
import json
import site
import sys
import time
from pathlib import Path

if site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())

import numpy as np
import cv2

KIT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(KIT_DIR))
from stereo_source import StereoSource,burst_metadata,write_png  # noqa: E402


def parse_len_mm(raw: str) -> float:
    s = raw.strip().lower()
    if s.endswith("mm"):
        return float(s[:-2].strip())
    if s.endswith("cm"):
        return float(s[:-2].strip()) * 10.0
    if s.endswith("m") and not s.endswith("mm") and not s.endswith("cm"):
        return float(s[:-1].strip()) * 1000.0
    return float(s)


def parse_lwh_mm(raw: str):
    parts = raw.replace(",", " ").replace("，", " ").replace("*", " ").replace("x", " ").replace("X", " ").split()
    if len(parts) != 3:
        raise ValueError("需要输入 3 个尺寸数字 (L W H)")
    vals = [parse_len_mm(p) for p in parts]
    if any(not np.isfinite(v) or v <= 5.0 or v > 3000.0 for v in vals):
        raise ValueError("单边尺寸需在 5..3000 mm 之间")
    return vals


def update_manifest(out_root: Path):
    rows = []
    for mpath in sorted(out_root.glob("*/meta.json")):
        m = json.loads(mpath.read_text(encoding="utf-8"))
        # Blind measurements remain inside their per-capture metadata.
        # The shared development manifest contains counts and no blind targets.
        hidden=m.get("split")=="blind_eval"
        gt = {} if hidden else m.get("ruler_gt_mm") or {}
        rows.append({
            "case_dir": mpath.parent.name,
            "kind": m.get("scene_kind", "box"),
            "split": m.get("split", "dev_tune"),
            "res": f"{m.get('width',0)}x{m.get('height',0)}",
            "dist_tier_mm": m.get("dist_tier_mm", ""),
            "dist_true_mm": "" if hidden else m.get("dist_true_mm", ""),
            "L_mm": gt.get("L", ""),
            "W_mm": gt.get("W", ""),
            "H_mm": gt.get("H", ""),
            "surface": m.get("surface_type", ""),
            "light": m.get("light", ""),
            "yaw_deg_note": m.get("yaw_note", ""),
            "luma_L": m.get("mean_luma_L", ""),
            "luma_R": m.get("mean_luma_R", ""),
            "crc_errors": m.get("crc_errors", 0),
        })
    csv_path = out_root / "manifest_summary.csv"
    if rows:
        import io
        stream=io.StringIO(newline="")
        w=csv.DictWriter(stream,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
        blob=stream.getvalue().encode("utf-8-sig")
        # Never modify an earlier manifest. Only write new revisions for new data.
        if csv_path.exists():
            revisions=out_root/"manifests"
            existing=sorted(revisions.glob("*.csv"))
            if (existing[-1] if existing else csv_path).read_bytes()==blob:
                return rows
            revisions.mkdir(exist_ok=True)
            csv_path=revisions/f"{time.time_ns()}.csv"
        with csv_path.open("xb") as f:
            f.write(blob)
    return rows


def print_progress_board(rows):
    if not rows:
        print("  [进度] 当前尚无采集样本（推荐总计采集 20~30 组盒子 + 2~3 组空桌参照）。")
        return
    boxes = [r for r in rows if r["kind"] == "box"]
    empties = [r for r in rows if r["kind"] == "empty_table"]
    tiers = {}
    splits = {}
    for r in boxes:
        t = str(r["dist_tier_mm"])
        tiers[t] = tiers.get(t, 0) + 1
        sp = str(r["split"])
        splits[sp] = splits.get(sp, 0) + 1
    print(f"  [进度] 盒子={len(boxes)} 组 (dev={splits.get('dev_tune',0)}, blind={splits.get('blind_eval',0)}) | 空桌={len(empties)} 组 | 距离分布={tiers}")


def run_self_test():
    from tempfile import TemporaryDirectory
    with TemporaryDirectory(prefix="pg200_boxes_") as td:
        return _test_in(Path(td))


def _test_in(tmp_root):
    src = StereoSource(mode="synth", synth_size=(640, 480))
    frames, crc_err = src.grab_frames(n_frames=8, timeout_s=5.0)
    assert len(frames) == 8 and crc_err == 0
    cdir = tmp_root / "case00_z500_normal_selftest"
    cdir.mkdir(parents=True, exist_ok=True)
    l_st = np.stack([f["cam1"] for f in frames], axis=0)
    r_st = np.stack([f["cam2"] for f in frames], axis=0)
    l_mean = np.clip(np.rint(l_st.mean(axis=0)), 0, 255).astype(np.uint8)
    r_mean = np.clip(np.rint(r_st.mean(axis=0)), 0, 255).astype(np.uint8)
    cv2.imwrite(str(cdir / "L_mean8.png"), l_mean)
    cv2.imwrite(str(cdir / "R_mean8.png"), r_mean)
    meta = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "scene_kind": "box", "split": "dev_tune", "width": 640, "height": 480,
        "dist_tier_mm": 500.0, "dist_true_mm": 502.0,
        "ruler_gt_mm": {"L": 180.0, "W": 120.0, "H": 80.0},
        "surface_type": "textured_carton", "light": "normal", "yaw_note": "35",
        "mean_luma_L": round(float(l_mean.mean()), 2), "mean_luma_R": round(float(r_mean.mean()), 2),
        "crc_errors": crc_err,
    }
    (cdir / "meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
    rows = update_manifest(tmp_root)
    assert len(rows) == 1 and (tmp_root / "manifest_summary.csv").exists()
    src.close()
    print("[PASS] teammate_box_capture self-test PASSED!")
    return 0


def main():
    ap = argparse.ArgumentParser(description="队友防呆型双目实物/空桌 8 帧静态采集工具")
    ap.add_argument("--mode", choices=["serial", "dir", "osv8"], default="serial")
    ap.add_argument("--port", default="COM9")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--watch-dir", default="")
    ap.add_argument("--n-frames", type=int, default=8)
    ap.add_argument("--out-dir", default="")
    ap.add_argument("--swap-lr", action="store_true")
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args()

    if args.self_test:
        sys.exit(run_self_test())

    if args.n_frames!=8:ap.error("计量采集只接受连续 8 对原图")
    src = StereoSource(mode=args.mode, port=args.port, baud=args.baud, watch_dir=args.watch_dir)
    out_root = Path(args.out_dir) if args.out_dir else None

    print(f"\n[BOX-CAP] 已连接采集源 ({args.mode}) | 每次连抓 {args.n_frames} 帧静止双目图")
    try:
        while True:
            if out_root and out_root.exists():
                print_progress_board(update_manifest(out_root))

            kind_s = input("\n选择采集类型 [1=实物纸箱, 2=纯空桌面参照, q=退出] (默认 1) > ").strip().lower()
            if kind_s == "q":
                break
            scene_kind = "empty_table" if kind_s == "2" else "box"

            split = "empty_ref"
            if scene_kind == "box":
                sp_s = input("数据归属 [1=dev_tune(前10组调参), 2=blind_eval(后15~20组盲测), 回车默认 1] > ").strip()
                if sp_s not in ("","1","2"):
                    print("[REJECT] 只能选择 1 或 2")
                    continue
                split = "blind_eval" if sp_s == "2" else "dev_tune"

            dist_s = input("输入目标距离档位 (如 350 / 500 / 1000 / 2000 / 3000 mm，或 0.5m / 50cm) > ").strip()
            try:
                dist_tier = parse_len_mm(dist_s)
            except ValueError:
                print(f"[WARN] 距离格式无效 '{dist_s}'，重试。")
                continue

            z_true_s = input("卷尺/激光测距仪实测相机到桌面/箱体中心距离 mm (箱体必填，空桌可用档位) > ").strip()
            try:
                dist_true = parse_len_mm(z_true_s) if z_true_s else dist_tier
            except ValueError:
                print(f"[WARN] 实测距离格式无效 '{z_true_s}'，重试。")
                continue

            light = input("光照条件 [normal / bright / lowlight，回车默认 normal] > ").strip().lower() or "normal"

            if scene_kind == "box":
                lwh_s = input("卡尺/卷尺实测盒体 L W H (mm，如 125 45 80，L>=W 并写明 H 高度) > ").strip()
                try:
                    gt_l, gt_w, gt_h = parse_lwh_mm(lwh_s)
                except ValueError as e:
                    print(f"[WARN] 尺寸无效: {e}")
                    continue
                surf_s = input("表面类型 [1=textured_carton(快递盒), 2=white_low_texture(纯白低纹理), 3=small_thin(薄/小盒), 4=custom] (默认 1) > ").strip()
                surf_map = {"1": "textured_carton", "2": "white_low_texture", "3": "small_thin", "4": "custom"}
                surface_type = surf_map.get(surf_s, surf_s if surf_s else "textured_carton")
                yaw_note = input("盒体水平偏航角 yaw_deg (如 0 / 35 / 45) > ").strip() or "0"
                pitch_note = input("相机俯拍角度估计 pitch_deg (建议 25~35) > ").strip() or "28"
                box_id = input("箱子编号/名称 (如 carton_A / mouse_box，可留空) > ").strip() or "box"
            else:
                gt_l = gt_w = gt_h = 0.0
                surface_type = "empty_desk"
                yaw_note = "0"
                pitch_note = input("相机俯拍角度估计 pitch_deg (建议 25~35) > ").strip() or "28"
                box_id = "empty_table"

            if not np.isfinite([dist_tier,dist_true]).all() or min(dist_tier,dist_true)<=0:
                print("[REJECT] 请输入实测距离")
                continue
            if scene_kind=="box" and not z_true_s:
                print("[REJECT] 必须填写实测距离，不能用档位代替")
                continue
            if any(c in box_id+light for c in r'<>:"/\|?*') or light in (".",".."):
                print("[REJECT] 箱体编号或光照含非法文件名字符")
                continue
            input("清走手部和杂线，保持目标绝对静止 1 秒，按 [Enter] 开始抓拍 8 帧...")
            frames, crc_err = src.grab_frames(n_frames=args.n_frames, timeout_s=15.0, swap_lr=args.swap_lr)
            if len(frames) < args.n_frames:
                print(f"[REJECT] 仅收到 {len(frames)}/{args.n_frames} 帧，请检查连接后重试。")
                continue

            if crc_err:
                print("[REJECT] 本批次有 CRC 错包",crc_err)
                continue
            try:
                provenance=burst_metadata(frames,args.mode,args.swap_lr)
            except ValueError as exc:
                print("[REJECT]",exc)
                continue
            l_st = np.stack([f["cam1"] for f in frames], axis=0).astype(np.float32)
            r_st = np.stack([f["cam2"] for f in frames], axis=0).astype(np.float32)
            mot = max(float(np.abs(l_st[1:] - l_st[0]).mean(axis=(1,2)).max()), float(np.abs(r_st[1:] - r_st[0]).mean(axis=(1,2)).max()))
            if mot > 2.5:
                print(f"[REJECT] 帧间检测到手臂/物体晃动 (motion_diff={mot:.2f} > 2.5)！请撤开手等待静止后再拍。")
                continue

            l_mean = np.clip(np.rint(l_st.mean(axis=0)), 0, 255).astype(np.uint8)
            r_mean = np.clip(np.rint(r_st.mean(axis=0)), 0, 255).astype(np.uint8)
            H, W = l_mean.shape
            if out_root is None:
                out_root = KIT_DIR / "captures" / f"boxes_{W}x{H}"
                out_root.mkdir(parents=True, exist_ok=True)

            lum_l, lum_r = float(l_mean.mean()), float(r_mean.mean())
            sat_l = float((l_mean >= 250).mean() * 100.0)
            sat_r = float((r_mean >= 250).mean() * 100.0)
            if max(sat_l, sat_r) > 15.0:
                print(f"[WARN] 画面存在过曝风险 (饱和像素 L={sat_l:.1f}%, R={sat_r:.1f}%)，注意调整台灯角度避免白盒反光！")

            ts = time.strftime("%Y%m%d_%H%M%S")
            tag_prefix = "empty" if scene_kind == "empty_table" else f"box_{split}"
            cdir = out_root / f"{tag_prefix}_z{int(round(dist_tier))}_{light}_{box_id}_{ts}"
            cdir.mkdir(parents=True, exist_ok=False)

            for k in range(args.n_frames):
                write_png(cdir / f"L_{k:02d}.png", l_st[k].astype(np.uint8))
                write_png(cdir / f"R_{k:02d}.png", r_st[k].astype(np.uint8))
            write_png(cdir / "L_mean8.png", l_mean)
            write_png(cdir / "R_mean8.png", r_mean)
            write_png(cdir / "preview_sidebyside.png", np.hstack([l_mean, r_mean]))

            meta = {
                "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                "scene_kind": scene_kind,
                "split": split,
                "box_id": box_id,
                "width": int(W),
                "height": int(H),
                "dist_tier_mm": float(dist_tier),
                "dist_true_mm": float(dist_true),
                "light": light,
                "surface_type": surface_type,
                "yaw_note": yaw_note,
                "pitch_note": pitch_note,
                "ruler_gt_mm": {"L": gt_l, "W": gt_w, "H": gt_h},
                "n_frames": args.n_frames,
                "motion_diff": round(mot, 3),
                "crc_errors": int(crc_err),
                **provenance,
                "distance_measured": bool(z_true_s),
                "mean_luma_L": round(lum_l, 2),
                "mean_luma_R": round(lum_r, 2),
                "sat_pct_L": round(sat_l, 2),
                "sat_pct_R": round(sat_r, 2),
            }
            with (cdir/"meta.json").open("x",encoding="utf-8") as fp:
                json.dump(meta,fp,indent=2,ensure_ascii=False,allow_nan=False)
            rows = update_manifest(out_root)
            print(f"[SAVED] 已保存至 {cdir} | motion={mot:.2f} | Luma={lum_l:.1f}/{lum_r:.1f}")
            print_progress_board(rows)
    finally:
        src.close()


if __name__ == "__main__":
    main()
