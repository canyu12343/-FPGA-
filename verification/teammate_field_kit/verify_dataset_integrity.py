#!/usr/bin/env python3
"""
verify_dataset_integrity.py — 队友实拍包 + 外部几何数据集一键完整性审计工具

检查内容：
  1. 棋盘格标定包：是否完成标定 JSON、有效对数 >= 15、RMS 误差达标、基线在 27.5~33.0 mm 内
  2. 实物/空桌实拍包：每组是否齐全 (L_00..07, R_00..07, L_mean8, R_mean8, meta.json)、
     是否有手抖/CRC错误/缺失尺寸真值、统计各距离档位及 dev_tune/blind_eval 分布缺口
  3. 外部数据集 D:\\FPGA\\datasets_external\\ 完整性核对
  4. 生成可读报告 CAPTURE_AUDIT_REPORT.md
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
EXT_DIR = KIT_DIR.parents[1] / "datasets_external"


def calibration_ok(cal,cdir):
    try:
        W,H=map(int,cal["image_size"])
        if (W,H) not in {(160,120),(640,480),(1280,720),(960,540)}:return False
        P,Q=[np.asarray(cal[k],float) for k in ("P1","P2")]
        for i in ("1","2"):
            K,D,R=[np.asarray(cal[s+i],float) for s in "KDR"]
            if (K.shape!=(3,3) or R.shape!=(3,3) or D.size not in (4,5,8,12,14)
                    or not all(np.isfinite(v).all() for v in (K,R,D))
                    or min(K[0,0],K[1,1])<=0 or not np.allclose(R.T@R,np.eye(3),atol=1e-4)
                    or np.linalg.det(R)<=0):return False
        if (P.shape!=(3,4) or Q.shape!=(3,4) or not np.isfinite([P,Q]).all()
                or not np.allclose(P[:,3],0) or not np.allclose(Q[1:,3],0)
                or not np.allclose(P[2],[0,0,1,0]) or not np.allclose(Q[2],[0,0,1,0])
                or min(P[0,0],P[1,1])<=0 or not np.allclose(P[:,0:2],Q[:,0:2])
                or not np.isclose(P[1,2],Q[1,2])):return False
        base=-Q[0,3]/Q[0,0]
        limit=.25 if W<=200 else .35 if W<=700 else .45
        used=cal.get("used_pairs")
        if used is not None:
            if len(set(used))!=len(used) or len(used)!=cal["valid_pairs"]:return False
            for name in used:
                if not name.startswith("pair_") or not name.endswith("_L.png") or Path(name).name!=name:return False
                prefix=name[:-6]
                if (cdir/(prefix+".excluded")).exists():return False
                for side in ("L","R"):
                    f=cdir/f"{prefix}_{side}.png"
                    im=cv2.imread(str(f),cv2.IMREAD_UNCHANGED) if f.is_file() else None
                    if im is None or im.shape!=(H,W) or im.dtype!=np.uint8:return False
                meta=cdir/(prefix+".json")
                if meta.is_file():
                    src=json.loads(meta.read_text(encoding="utf-8-sig"))
                    if src.get("source_mode")=="synth":return False
                    if any(k in cal and cal[k]!=src.get(k) for k in ("swap_lr","source_mode")):return False
        return bool(cal["verdict"]=="PASS" and cal.get("source_mode")!="synth"
                and 27.5<=base<=33 and abs(cal["baseline_mm"]-base)<.1
                and 0<=cal["rms_stereo_px"]<=limit
                and np.isclose(P[0,2]-Q[0,2],cal.get("d_cx",0.),atol=.001))
    except (KeyError,IndexError,ValueError,TypeError,ZeroDivisionError,cv2.error):
        return False


def audit_captures(cap_root: Path,dev_only=False):
    cal_reports=[]
    for cdir in sorted(cap_root.glob("calib_*")):
        if not cdir.is_dir():continue
        pairs=sum(1 for p in cdir.glob("pair_*_L.png")
                  if (cdir/(p.name[:-6]+"_R.png")).is_file() and not (cdir/(p.name[:-6]+".excluded")).exists())
        js=list(cdir.glob("calib_*.json"))
        cal=json.loads(js[0].read_text(encoding="utf-8-sig")) if js else None
        if cal and not (len(js)==1 and calibration_ok(cal,cdir) and 15<=cal.get("valid_pairs",0)<=pairs):
            cal["verdict"]="WARN_NEED_MORE_OR_REDO"
        cal_reports.append({"dir":cdir.name,"raw_pairs":pairs,"calib":cal})

    box_reports = []
    for broot in sorted(cap_root.glob("boxes_*")):
        if not broot.is_dir():
            continue
        cases = []
        for mpath in sorted(broot.glob("*/meta.json")):
            cdir = mpath.parent
            if dev_only and not cdir.name.startswith(("box_dev_tune_","empty_")):continue
            m = json.loads(mpath.read_text(encoding="utf-8-sig"))
            n_req = int(m.get("n_frames", 0))
            missing = []
            for k in range(8):
                if not (cdir / f"L_{k:02d}.png").exists():
                    missing.append(f"L_{k:02d}.png")
                if not (cdir / f"R_{k:02d}.png").exists():
                    missing.append(f"R_{k:02d}.png")
            for fn in ("L_mean8.png", "R_mean8.png", "preview_sidebyside.png"):
                if not (cdir / fn).exists():
                    missing.append(fn)
            shape=(int(m.get("height",0)),int(m.get("width",0)))
            shape_ok=n_req==8 and not missing
            stationary=True
            if shape_ok:
                for eye in "LR":
                    raw=[cv2.imread(str(cdir/f"{eye}_{k:02d}.png"),cv2.IMREAD_UNCHANGED) for k in range(n_req)]
                    avg=cv2.imread(str(cdir/f"{eye}_mean8.png"),cv2.IMREAD_UNCHANGED)
                    if not all(x is not None and x.shape==shape and x.dtype==np.uint8 for x in raw+[avg]):
                        shape_ok=False
                        break
                    stack=np.stack(raw).astype("f")
                    if np.max(abs(stack[1:]-stack[0]).mean(axis=(1,2)))>2.5:stationary=False
                    if np.max(abs(np.rint(stack.mean(axis=0))-avg))>1:
                        shape_ok=False
            gt=m.get("ruler_gt_mm") or {}
            if m.get("scene_kind")=="empty_table":
                gt_ok=m.get("split")=="empty_ref"
            else:
                vals=[float(gt.get(k,0)) for k in ("L","W","H")]
                dist=float(m.get("dist_true_mm",0))
                gt_ok=bool(np.isfinite(vals+[dist]).all() and min(vals)>5 and dist>0 and
                           m.get("distance_measured",True) and m.get("split") in ("dev_tune","blind_eval"))
            mode=m.get("source_mode","unknown")
            seq=m.get("source_ids",[])
            continuity=True
            if mode in ("osv8","serial"):
                wrap=2**(32 if mode=="osv8" else 16)
                continuity=len(seq)==8 and all(isinstance(v,int) and 0<=v<wrap for v in seq) and all(
                    (b-a)%wrap==1 for a,b in zip(seq,seq[1:]))
            split=m.get("split")
            prefix={"empty_ref":"empty_","dev_tune":"box_dev_tune_","blind_eval":"box_blind_eval_"}.get(split)
            split_ok=bool(prefix and cdir.name.startswith(prefix))
            ok=bool(split_ok and shape_ok and gt_ok and stationary and continuity and int(m.get("crc_errors",-1))==0
                    and 0<=float(m.get("motion_diff",99))<=2.5 and mode!="synth")
            cases.append({
                "name": cdir.name,
                "kind": m.get("scene_kind", "box"),
                "split": m.get("split", "dev_tune"),
                "dist_mm": float(m.get("dist_true_mm", m.get("dist_tier_mm", 0))),
                "surface": m.get("surface_type", ""),
                "light": m.get("light", ""),
                "ok": ok, "split_ok":split_ok, "mode":mode, "stationary":stationary, "continuity":continuity,
                "missing": missing,
                "shape_ok": shape_ok,
                "gt_ok": gt_ok,
            })
        box_reports.append({"root": broot.name, "cases": cases})
    return cal_reports, box_reports


def audit_external(ext_dir: Path):
    info = {}
    mosd = ext_dir / "mOSD"
    if mosd.exists():
        pcds = list(mosd.rglob("*.pcd"))
        info["mOSD_pcd_count"] = len(pcds)
    else:
        info["mOSD_pcd_count"] = 0

    p3d_samples = ext_dir / "parcel3d_sample"
    if p3d_samples.exists():
        imgs = list(p3d_samples.rglob("*.png")) + list(p3d_samples.rglob("*.jpg"))
        jsons = list(p3d_samples.rglob("*.json"))
        info["parcel3d_sample_imgs"] = len(imgs)
        info["parcel3d_sample_jsons"] = len(jsons)
    else:
        info["parcel3d_sample_imgs"] = 0
        info["parcel3d_sample_jsons"] = 0

    info["cuberefine_repo"] = (ext_dir / "CubeRefine-R-CNN").exists()
    info["parcel3d_web_repo"] = (ext_dir / "parcel3d_repo").exists()
    return info


def main():
    ap = argparse.ArgumentParser(description="队友采集数据包 & 外部数据集完整性核查")
    ap.add_argument("--cap-root", default=str(KIT_DIR / "captures"))
    ap.add_argument("--ext-dir", default=str(EXT_DIR))
    ap.add_argument("--report",type=Path)
    ap.add_argument("--dev-only",action="store_true",help="do not open blind case files")
    args = ap.parse_args()

    cap_root = Path(args.cap_root)
    if not cap_root.is_dir():raise FileNotFoundError(cap_root)
    cal_reports, box_reports = audit_captures(cap_root,args.dev_only)
    ext_info = audit_external(Path(args.ext_dir))

    lines = [
        "# 队友采集数据包 & 外部参考数据集验收报告",
        f"- 检查时间：{time.strftime('%Y-%m-%d %H:%M:%S')}",
        "",
        "## 一、外部参考数据集（D:\\FPGA\\datasets_external）",
        f"- `mOSD` 点云/分割文件数：`{ext_info['mOSD_pcd_count']}`",
        f"- `CubeRefine-R-CNN` 代码库：`{'已就绪' if ext_info['cuberefine_repo'] else '缺失'}`",
        f"- `Parcel3D` 本地样本图/标注：`{ext_info['parcel3d_sample_imgs']} 图 / {ext_info['parcel3d_sample_jsons']} JSON`",
        "",
        "## 二、棋盘格双目标定检查",
    ]
    if not cal_reports:
        lines.append("- [待采集] `captures/calib_*` 尚无队友实拍标定包。")
    for cr in cal_reports:
        c = cr["calib"]
        if c:
            lines.append(
                f"- `{cr['dir']}`：原始 `{cr['raw_pairs']}` 对 → 净有效 `{c['valid_pairs']}` 对 | "
                f"RMS=`{c['rms_stereo_px']} px` | B=`{c['baseline_mm']} mm` | fx=`{c['fx']}` | 判定=**{c['verdict']}**"
            )
        else:
            lines.append(f"- `{cr['dir']}`：原始 `{cr['raw_pairs']}` 对，尚未生成 `calib_*.json`。")

    lines.append("")
    lines.append("## 三、实物纸箱与空桌采集检查")
    if not box_reports:
        lines.append("- [待采集] `captures/boxes_*` 尚无队友实拍箱体包。")
    for br in box_reports:
        cs = br["cases"]
        ok_n = sum(1 for x in cs if x["ok"])
        boxes = [x for x in cs if x["kind"] == "box"]
        empties = [x for x in cs if x["kind"] == "empty_table"]
        dev_n = sum(1 for x in boxes if x["split"] == "dev_tune")
        bld_n = sum(1 for x in boxes if x["split"] == "blind_eval")
        lines.append(f"### 分辨率目录 `{br['root']}`（总完整率 `{ok_n}/{len(cs)}`）")
        lines.append(f"- 空桌参照：`{len(empties)}` 组（建议 >= 2 组）")
        lines.append(f"- 实物盒子：`{len(boxes)}` 组（`dev_tune={dev_n}`，建议 >= 10；`blind_eval={bld_n}`，建议 >= 15）")
        for x in cs:
            if not x["ok"]:
                lines.append(f"  - [异常] `{x['name']}` missing={x['missing']} shape_ok={x['shape_ok']} gt_ok={x['gt_ok']} split={x['split_ok']} static={x['stationary']} sequence={x['continuity']}")

    if args.dev_only:lines.insert(1,"仅检查开发与空桌包，未读盲测数据。")
    rep_text="\n".join(lines)+"\n"
    out_md=args.report or KIT_DIR/"audit_runs"/str(time.time_ns())/"CAPTURE_AUDIT_REPORT.md"
    if cap_root.resolve() in out_md.resolve().parents or Path(args.ext_dir).resolve() in out_md.resolve().parents:
        raise ValueError("report must be outside original data")
    out_md.parent.mkdir(parents=True,exist_ok=True)
    with out_md.open("x",encoding="utf-8") as report:
        report.write(rep_text)
    print(out_md)
    print(rep_text)


if __name__ == "__main__":
    main()
