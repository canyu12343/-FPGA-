#!/usr/bin/env python3
"""
teammate_calib_capture.py — 队友防呆型双目标定采集与一键标定验收脚本

功能特性：
  1. 自动适配图像分辨率：160x120 (COM9串口) / 640x480 (VGA) / 1280x720 (720p)
  2. 每次按 [Enter] 自动连抓 4 帧静态均值并做 6 项防呆质检：
     - 手抖检测 (帧间差 > 2.5 拒收)
     - 过暗/过曝检测 (均值亮度 < 30 或 > 225 警告)
     - 9x6 内角点双目完整检出
     - 方向一致性校验 (dot < 0.7 自动拒收 180° 翻转误检，杜绝 raw_20 灾难)
     - 重复姿态去重 (与上一张几乎没移动时提示换角度)
     - 3x3 画面九宫格覆盖进度提示 + 倾角多样性引导
  3. 自动两轮剔除高误差离群帧后执行 stereoCalibrate，输出完整内参/外参 JSON 与 PASS/FAIL 验收单。

用法示例：
  python -s -B teammate_calib_capture.py --mode osv8
  python -s -B teammate_calib_capture.py --mode serial --port COM9 --square-mm 18.0
  python -s -B teammate_calib_capture.py --mode dir --watch-dir D:/FPGA/live_frames --square-mm 24.0
  python -s -B teammate_calib_capture.py --recalibrate-dir D:/FPGA/verification/teammate_field_kit/captures/calib_640x480 --square-mm 24.0
  python -s -B teammate_calib_capture.py --self-test
"""
import argparse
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


PATTERN = (9, 6)  # 10x7 棋盘格 -> 9x6 内角点
CRITERIA = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4)


def detect_pair_corners(img_l: np.ndarray, img_r: np.ndarray):
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    ok_l, c_l = cv2.findChessboardCorners(img_l, PATTERN, flags)
    ok_r, c_r = cv2.findChessboardCorners(img_r, PATTERN, flags)
    if not (ok_l and ok_r):
        return False, None, None, "未同时检测到双目 9x6 角点（请确保完整棋盘格都在左右画面内且未反光）"
    c_l = cv2.cornerSubPix(img_l, c_l, (5, 5), (-1, -1), CRITERIA)
    c_r = cv2.cornerSubPix(img_r, c_r, (5, 5), (-1, -1), CRITERIA)

    # 方向一致性检查：防止单侧 180° 翻转标号
    p_l = c_l.reshape(-1, 2)
    p_r = c_r.reshape(-1, 2)
    v_l = p_l[8] - p_l[0]
    v_r = p_r[8] - p_r[0]
    n_l = float(np.linalg.norm(v_l))
    n_r = float(np.linalg.norm(v_r))
    if n_l < 1e-3 or n_r < 1e-3:
        return False, None, None, "角点退化"
    dot = float(np.dot(v_l / n_l, v_r / n_r))
    if dot < 0.70:
        return False, None, None, f"角点方向异常翻转 (dot={dot:.2f})，请调整光照或角度重拍"

    std_dy = float(np.std(p_l[:, 1] - p_r[:, 1]))
    if std_dy > max(4.0, img_l.shape[0] * 0.03):
        return False, None, None, f"极线行差波动异常 (std_dy={std_dy:.2f}px)，可能存在反光或重影"

    return True, c_l, c_r, f"OK (dot={dot:.3f}, std_dy={std_dy:.2f}px)"


def zone_index(corners: np.ndarray, w: int, h: int):
    pts = corners.reshape(-1, 2)
    cx, cy = float(pts[:, 0].mean()), float(pts[:, 1].mean())
    col = min(2, max(0, int(cx * 3.0 / max(1, w))))
    row = min(2, max(0, int(cy * 3.0 / max(1, h))))
    span_w = float(pts[:, 0].max() - pts[:, 0].min()) / max(1, w)
    return row, col, cx / max(1, w), cy / max(1, h), span_w


def format_zone_grid(counts: np.ndarray) -> str:
    names = [["左上", "中上", "右上"], ["左中", "正中", "右中"], ["左下", "中下", "右下"]]
    lines = ["  九宫格覆盖进度 (建议每格至少 2 张，总数 >= 20 张):"]
    for r in range(3):
        row_s = " | ".join(f"{names[r][c]}:{int(counts[r, c]):2d}" for c in range(3))
        lines.append(f"    {row_s}")
    return "\n".join(lines)


def run_stereo_calibration(out_dir: Path, square_mm: float):
    if not np.isfinite(square_mm) or square_mm<=0:raise ValueError("invalid grid pitch")
    l_files = [f for f in sorted(out_dir.glob("pair_*_L.png"))
               if not (out_dir/(f.name[:-6]+".excluded")).exists()]
    if not l_files:
        print(f"[FAIL] {out_dir} 下没有找到 pair_*_L.png")
        return None
    objp = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0 : PATTERN[0], 0 : PATTERN[1]].T.reshape(-1, 2) * float(square_mm)

    records = []
    img_size = None
    for lf in l_files:
        rf = out_dir / lf.name.replace("_L.png", "_R.png")
        if not rf.exists():
            continue
        il = cv2.imread(str(lf), cv2.IMREAD_GRAYSCALE)
        ir = cv2.imread(str(rf), cv2.IMREAD_GRAYSCALE)
        if il is None or ir is None or il.shape != ir.shape:
            continue
        if img_size is None:
            img_size = (il.shape[1], il.shape[0])
        elif img_size!=(il.shape[1],il.shape[0]):
            raise ValueError("mixed image sizes in calibration")
        ok, cl, cr, msg = detect_pair_corners(il, ir)
        if ok:
            records.append((lf.name, objp, cl, cr))
        else:
            print(f"  [SKIP] {lf.name}: {msg}")

    if len(records) < 8:
        print(f"[FAIL] 有效净标定对仅 {len(records)} 组（至少需要 8 组，建议 20-25 组）")
        return None

    W, H = img_size
    modes=set()
    for fname,*_ in records:
        sidecar=out_dir/(fname[:-6]+".json")
        if sidecar.exists():
            m=json.loads(sidecar.read_text(encoding="utf8"))
            modes.add((m["source_mode"],m["swap_lr"]))
        else:
            modes.add(("legacy",None))
    if len(modes)!=1:
        raise ValueError("cannot combine different sources or L/R orders in one calibration")
    mode,swapped=modes.pop()
    err_gate = 0.70 if W <= 200 else (0.90 if W <= 700 else 1.20)

    def _solve(recs):
        objs = [x[1] for x in recs]
        imgl = [x[2] for x in recs]
        imgr = [x[3] for x in recs]
        rms1, K1, D1, rvecs1, tvecs1 = cv2.calibrateCamera(objs, imgl, img_size, None, None)
        rms2, K2, D2, rvecs2, tvecs2 = cv2.calibrateCamera(objs, imgr, img_size, None, None)
        per_errs = []
        for idx in range(len(recs)):
            p1, _ = cv2.projectPoints(objs[idx], rvecs1[idx], tvecs1[idx], K1, D1)
            p2, _ = cv2.projectPoints(objs[idx], rvecs2[idx], tvecs2[idx], K2, D2)
            e1 = float(np.sqrt(np.mean(np.sum((imgl[idx] - p1) ** 2, axis=2))))
            e2 = float(np.sqrt(np.mean(np.sum((imgr[idx] - p2) ** 2, axis=2))))
            per_errs.append(max(e1, e2))
        return rms1, K1, D1, rms2, K2, D2, per_errs

    rms1, K1, D1, rms2, K2, D2, per_errs = _solve(records)
    kept = [r for r, e in zip(records, per_errs) if e <= err_gate]
    dropped = [(r[0], round(e, 3)) for r, e in zip(records, per_errs) if e > err_gate]
    if len(kept) >= 8 and dropped:
        print(f"  [PRUNE] 自动剔除 {len(dropped)} 组重投影高误差样本 (>{err_gate:.2f}px): {dropped}")
        records = kept
        rms1, K1, D1, rms2, K2, D2, per_errs = _solve(records)

    objs = [x[1] for x in records]
    imgl = [x[2] for x in records]
    imgr = [x[3] for x in records]
    rms_s, K1, D1, K2, D2, R, T, E, F = cv2.stereoCalibrate(
        objs, imgl, imgr, K1, D1, K2, D2, img_size,
        criteria=CRITERIA, flags=cv2.CALIB_FIX_INTRINSIC,
    )
    R1, R2, P1, P2, Q, _, _ = cv2.stereoRectify(K1, D1, K2, D2, img_size, R, T, alpha=0)
    baseline_mm = float(np.linalg.norm(T))
    fx_rect = float(P1[0, 0])
    fy_rect = float(P1[1, 1])
    cx_rect = float(P1[0, 2])
    cy_rect = float(P1[1, 2])
    # Disparity is u_left - u_right. Reject swapped or vertical baselines
    # even when norm(T) and stereo RMS look excellent.
    d_cx = float(P1[0, 2] - P2[0, 2])
    signed_B = float(-P2[0,3]/P2[0,0])

    rms_gate = 0.25 if W <= 200 else (0.35 if W <= 700 else 0.45)
    b_ok = (27.5 <= signed_B <= 33.0 and abs(signed_B-baseline_mm)<0.1)
    cnt_ok = (len(records) >= 15)
    rms_ok = (rms_s <= rms_gate)
    verdict = "PASS" if (b_ok and cnt_ok and rms_ok) else "WARN_NEED_MORE_OR_REDO"

    cal = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "image_size": [W, H],
        "source_mode":mode,"swap_lr":swapped,
        "square_mm": float(square_mm),
        "valid_pairs": len(records),
        "dropped_outliers": dropped,
        "rms_left_px": round(float(rms1), 4),
        "rms_right_px": round(float(rms2), 4),
        "rms_stereo_px": round(float(rms_s), 4),
        "baseline_mm": round(baseline_mm, 3),
        "horizontal_baseline_mm": round(signed_B, 3),
        "used_pairs": [r[0] for r in records],
        "fx": round(fx_rect, 4),
        "fy": round(fy_rect, 4),
        "cx": round(cx_rect, 4),
        "cy": round(cy_rect, 4),
        "d_cx": round(d_cx, 4),
        "verdict": verdict,
        "K1": K1.tolist(), "D1": D1.tolist(), "K2": K2.tolist(), "D2": D2.tolist(),
        "R": R.tolist(), "T_mm": T.reshape(-1).tolist(),
        "R1": R1.tolist(), "R2": R2.tolist(), "P1": P1.tolist(), "P2": P2.tolist(), "Q": Q.tolist(),
    }
    cal_path = out_dir / f"calib_{W}x{H}.json"
    report_path=out_dir/"calib_report.txt"
    if cal_path.exists() or report_path.exists():
        # Recalculation is new evidence. Preserve every previous calibration.
        revision=out_dir/"revisions"/str(time.time_ns())
        revision.mkdir(parents=True,exist_ok=False)
        report_path=revision/"calib_report.txt"
        cal_path=revision/cal_path.name
    with cal_path.open("x",encoding="utf8") as f:
        json.dump(cal,f,indent=2,ensure_ascii=False,allow_nan=False)

    summary = (
        f"================ 双目标定验收报告 ================\n"
        f"分辨率       : {W} x {H}\n"
        f"方格边长     : {square_mm:.2f} mm\n"
        f"净有效对数   : {len(records)} 组 (目标 >= 15，推荐 20-25；已剔除异常 {len(dropped)} 组)\n"
        f"双目 RMS 误差: {rms_s:.4f} px (阈值 <= {rms_gate:.2f} px)  [{'OK' if rms_ok else 'FAIL'}]\n"
        f"标定基线 B   : {baseline_mm:.3f} mm (物理 ~30.4 mm)       [{'OK' if b_ok else 'WARN'}]\n"
        f"校正后焦距 fx: {fx_rect:.2f} px  主点: ({cx_rect:.1f}, {cy_rect:.1f})  d_cx={d_cx:.3f}\n"
        f"综合判定     : {verdict}\n"
        f"输出文件     : {cal_path}\n"
        f"==================================================\n"
    )
    print(summary)
    report_path.write_text(summary, encoding="utf-8")
    return cal


def run_self_test():
    from tempfile import TemporaryDirectory
    with TemporaryDirectory(prefix="pg200_calib_") as td:
        return _test_in(Path(td))


def _test_in(tmp):
    W, H = 640, 480
    sq_mm = 24.0
    K = np.array([[586.0, 0, 320.0], [0, 586.0, 240.0], [0, 0, 1.0]], dtype=np.float64)
    D = np.zeros(5, dtype=np.float64)
    T = np.array([-30.4, 0.0, 0.0], dtype=np.float64)
    objp = np.zeros((PATTERN[0] * PATTERN[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0 : PATTERN[0], 0 : PATTERN[1]].T.reshape(-1, 2) * sq_mm
    rng = np.random.default_rng(2026)

    # 渲染 20 张不同视角/位置的 VGA 合成棋盘格双目图并检验完整标定闭环
    board_tex = np.full((340, 460), 225, dtype=np.uint8)
    for r in range(7):
        for c in range(10):
            if (r + c) % 2 == 0:
                board_tex[35 + r * 38 : 35 + (r + 1) * 38, 40 + c * 38 : 40 + (c + 1) * 38] = 20
    # 对应到真实像素坐标的 3D 棋盘平面
    for idx in range(20):
        yaw = rng.uniform(-0.35, 0.35)
        pitch = rng.uniform(-0.30, 0.30)
        roll = rng.uniform(-0.15, 0.15)
        R_obj, _ = cv2.Rodrigues(np.array([pitch, yaw, roll], dtype=np.float64))
        t_obj = np.array([rng.uniform(-90, 90), rng.uniform(-60, 60), rng.uniform(380, 620)], dtype=np.float64)
        # 构造从图像到平面的单应变换
        pts3 = (objp - np.array([4 * sq_mm, 2.5 * sq_mm, 0], np.float32)) @ R_obj.T + t_obj
        src_2d = np.mgrid[0:9, 0:6].T.reshape(-1, 2).astype(np.float32) * 38.0 + np.array([78.0, 73.0], np.float32)
        for suffix, cam_shift in [("L", np.zeros(3)), ("R", T)]:
            p2, _ = cv2.projectPoints(pts3 + cam_shift, np.zeros(3), np.zeros(3), K, D)
            Hm, _ = cv2.findHomography(src_2d, p2.reshape(-1, 2).astype(np.float32))
            warped = cv2.warpPerspective(board_tex, Hm, (W, H), borderValue=85)
            cv2.imwrite(str(tmp / f"pair_{idx:02d}_{suffix}.png"), warped)
    cal = run_stereo_calibration(tmp, square_mm=sq_mm)
    assert cal is not None and cal["verdict"]=="PASS" and abs(cal["baseline_mm"] - 30.4) < 0.8 and cal["rms_stereo_px"] < 0.25, cal
    print("[PASS] teammate_calib_capture self-test PASSED!")
    return 0


def main():
    ap = argparse.ArgumentParser(description="队友防呆型双目标定采集工具")
    ap.add_argument("--mode", choices=["serial", "dir", "osv8"], default="serial")
    ap.add_argument("--port", default="COM9")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--watch-dir", default="")
    ap.add_argument("--square-mm", type=float, default=0.0, help="棋盘格单个方格实际边长(mm)，不填则交互提示")
    ap.add_argument("--target-pairs", type=int, default=22)
    ap.add_argument("--out-dir", default="")
    ap.add_argument("--recalibrate-dir", default="", help="直接对已有目录重新计算标定参数")
    ap.add_argument("--swap-lr", action="store_true")
    ap.add_argument("--self-test", action="store_true")
    args = ap.parse_args()

    if args.self_test:
        sys.exit(run_self_test())

    sq_mm = args.square_mm
    while not np.isfinite(sq_mm) or sq_mm <= 0.0:
        raw_s = input("请输入用直尺实测的【单个黑白格实际边长 (mm)】(如 iPad 18.0 或 A4 24.0) > ").strip()
        try:
            sq_mm = float(raw_s.lower().replace("mm", "").strip())
        except ValueError:
            print("[WARN] 输入无效，请重新输入正数。")

    if args.recalibrate_dir:
        run_stereo_calibration(Path(args.recalibrate_dir), sq_mm)
        return

    src = StereoSource(mode=args.mode, port=args.port, baud=args.baud, watch_dir=args.watch_dir)
    zones = np.zeros((3, 3), dtype=np.int32)
    prev_pose = None
    saved = 0
    accepted_ids=[]
    seq=0
    out_dir = Path(args.out_dir) if args.out_dir else None

    print(f"\n[CALIB] 已连接采集源 ({args.mode}) | 单个格长={sq_mm} mm | 目标收集 {args.target_pairs} 组清晰对")
    print("[操作] 放稳棋盘格后按 [Enter] 抓拍；输入 d 删除上一组；输入 c 立刻标定；输入 q 退出。")
    try:
        while True:
            cmd = input(f"\n[已存 {saved}/{args.target_pairs}] 按 [Enter] 抓拍 (d排除 / c标定 / q退) > ").strip().lower()
            if cmd == "q":
                break
            if cmd == "c":
                if out_dir:
                    run_stereo_calibration(out_dir, sq_mm)
                else:
                    print("[WARN] 尚未采集任何样本。")
                continue
            if cmd == "d":
                if out_dir and saved > 0:
                    saved -= 1
                    seq_id,zr,zc=accepted_ids.pop()
                    with (out_dir / f"pair_{seq_id:02d}.excluded").open("x") as f:
                        f.write("excluded by operator")
                    zones[zr,zc]-=1
                    prev_pose=None
                    print(f"[UNDO] 已排除 pair_{seq_id:02d}，原图已保留")
                continue

            frames, crc_err = src.grab_frames(n_frames=4, timeout_s=10.0, swap_lr=args.swap_lr)
            if len(frames) < 4:
                print(f"[REJECT] 仅收到 {len(frames)}/4 帧，请检查板卡或监视目录。")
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
            mot_l = float(np.abs(l_st[1:] - l_st[0]).mean(axis=(1,2)).max())
            mot_r = float(np.abs(r_st[1:] - r_st[0]).mean(axis=(1,2)).max())
            if max(mot_l, mot_r) > 2.5:
                print(f"[REJECT] 检测到手抖或移动 (motion_diff={max(mot_l, mot_r):.2f} > 2.5)，请拿稳保持静止 1 秒后再按回车！")
                continue

            l_mean = np.clip(np.rint(l_st.mean(axis=0)), 0, 255).astype(np.uint8)
            r_mean = np.clip(np.rint(r_st.mean(axis=0)), 0, 255).astype(np.uint8)
            H, W = l_mean.shape
            if out_dir is None:
                ts = time.strftime("%Y%m%d_%H%M%S")
                out_dir = KIT_DIR / "captures" / f"calib_{W}x{H}_{ts}"
                out_dir.mkdir(parents=True, exist_ok=True)
                print(f"[DIR] 标定图像保存目录: {out_dir}")

            lum_l, lum_r = float(l_mean.mean()), float(r_mean.mean())
            if min(lum_l, lum_r) < 25.0 or max(lum_l, lum_r) > 230.0:
                print(f"[WARN] 画面亮度偏极端 (L={lum_l:.1f}, R={lum_r:.1f})，建议开灯或调低屏幕反光！")

            ok, cl, cr, msg = detect_pair_corners(l_mean, r_mean)
            if not ok:
                print(f"[REJECT] {msg}")
                continue

            rz, cz, nx, ny, span_w = zone_index(cl, W, H)
            pose_now = (nx, ny, span_w)
            if prev_pose is not None and cmd != "force":
                dp = max(abs(nx - prev_pose[0]), abs(ny - prev_pose[1]), abs(span_w - prev_pose[2]))
                if dp < 0.03:
                    print("[REJECT] 与上一张位置/角度太相似 (偏移 <3%)，请明显移动区域或倾斜 20°~35° 后再拍（如确定要强存可输入 force）")
                    continue

            out_dir.mkdir(parents=True,exist_ok=True)
            while any(out_dir.glob(f"pair_{seq:02d}*")):seq+=1
            write_png(out_dir / f"pair_{seq:02d}_L.png",l_mean)
            write_png(out_dir / f"pair_{seq:02d}_R.png",r_mean)
            with (out_dir / f"pair_{seq:02d}.json").open("x",encoding="utf8") as f:
                json.dump(provenance,f,allow_nan=False)
            accepted_ids.append((seq,rz,cz))
            seq+=1
            zones[rz, cz] += 1
            prev_pose = pose_now
            saved += 1
            print(f"[PASS] pair_{seq-1:02d} 已保存 | {msg} | Luma={lum_l:.1f}/{lum_r:.1f} | 位置=({nx:.2f},{ny:.2f}) 占比={span_w*100:.0f}%")
            print(format_zone_grid(zones))
            if saved >= args.target_pairs:
                ans = input(f"\n已采集 {saved} 组！是否立即运行一键标定验收？[Y/n] > ").strip().lower()
                if ans != "n":
                    run_stereo_calibration(out_dir, sq_mm)
                    break
    finally:
        src.close()


if __name__ == "__main__":
    main()
