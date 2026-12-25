"""Audit only development and empty-reference groups. Keep detailed results local."""
from pathlib import Path
import json,hashlib,time,math
import cv2
import numpy as np
from collections import Counter

def need(value,msg):
    if not value:raise ValueError(msg)
def payload(p):
    need(p.resolve()==p and p.is_file() and p.stat().st_nlink==1,"不是原始普通文件 "+p.name)
    return p.read_bytes()
def sha(b):return hashlib.sha256(b).hexdigest()
def finite(n):return type(n) in (float,int) and math.isfinite(n)
def case(p,empty):
    meta=payload(p/"meta.json")
    m=json.loads(meta)
    split="empty_ref" if empty else "dev_tune"
    need(m["split"]==split and m["scene_kind"]==("empty_table" if empty else "box"),"分组不符")
    need((m["width"],m["height"],m["n_frames"])==(640,480,8) and
         m["source_mode"]=="osv8" and m["frame_numbers_verified"] is True and
         m["swap_lr"] is False and m["app_crc_checked"] is False and m["crc_errors"]==0,"来源或眼序异常")
    ids=m["source_ids"]
    need(len(ids)==8 and all(type(k) is int and 0<=k<2**32 for k in ids)
         and all((b-a)%2**32==1 for a,b in zip(ids,ids[1:])),"帧号中断")
    need(all(finite(m[k]) and m[k]>0 for k in ("dist_tier_mm","dist_true_mm")),"距离无效")
    if not empty:
        a,b,c=[m["ruler_gt_mm"][k] for k in "LWH"]
        need(m["distance_measured"] is True and all(finite(t) and t>5 for t in (a,b,c))
             and a>=b,"距离或尺寸缺失")
    files={"meta.json":meta}
    def img(name,shape=(480,640)):
        raw=payload(p/name)
        need(raw.startswith(b"\x89PNG\r\n\x1a\n"),"原图需为 PNG")
        pix=cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_UNCHANGED)
        need(pix is not None and pix.shape==shape and pix.dtype==np.uint8,"图像规格错误 "+name)
        files[name]=raw
        return pix
    mot=0.;averages=[]
    for eye in "LR":
        data=np.stack([img(f"{eye}_{j:02d}.png") for j in range(8)]).astype('f')
        avg=np.rint(data.mean(0)).astype('u1')
        need(np.array_equal(img(eye+"_mean8.png"),avg),"均值图与原图不符")
        mot=max(mot,float(np.abs(data[1:]-data[0]).mean(axis=(1,2)).max()))
        averages.append(avg)
    need(np.array_equal(img("preview_sidebyside.png",(480,1280)),np.hstack(averages)),"预览错配")
    need(mot<=2.5 and finite(m["motion_diff"]) and abs(mot-m["motion_diff"])<=.00051,"帧间运动")
    signature=sha(b"".join(files[f"{a}_{k:02d}.png"] for k in range(8) for a in "LR"))
    return files,dict(folder=p.name,split=split,distance=m["dist_true_mm"],tier=m["dist_tier_mm"],
                      max_change=round(mot,4),frames=ids,raw_sha256=signature)

def audit(root,cfg):
    base=root/"verification/teammate_field_kit/captures/boxes_640x480"
    need(base.is_dir() and base==base.resolve(),"请先在本目录用 04 采集")
    entries=[];problems=[];hashes={};seen=set();counts=Counter()
    # Do not read a summary manifest: it can contain blind labels.
    for kind in ("empty_","box_dev_tune_"):
        for d in sorted(base.glob(kind+"*")):
            try:
                need(d==d.resolve() and d.is_dir(),"目录异常")
                files,rec=case(d,kind=="empty_")
                need(rec["raw_sha256"] not in seen,"整组原图重复")
            except (ValueError,KeyError,TypeError,OSError,cv2.error) as e:
                problems.append([d.name,str(e)])
                continue
            seen.add(rec["raw_sha256"])
            entries.append(rec)
            prefix=d.relative_to(root).as_posix()+"/"
            hashes.update({prefix+k:sha(b) for k,b in files.items()})
            tier=rec["tier"]
            band="empty" if kind=="empty_" else ("near" if 350<=tier<=500 else str(int(tier)) if tier in (1000,2000,3000) else "other")
            counts[band]+=1
    need(entries or problems,"没有空桌或开发组。盲测目录不参与审核")
    wanted=dict(empty=2,near=4,other=0,**{"1000":3,"2000":2,"3000":1})
    missing={k:v-counts[k] for k,v in wanted.items() if counts[k]<v}
    name=str(time.time_ns())
    report=root/"verification/teammate_field_kit/audit_runs"/name
    need(report.resolve()==report,"审核目录异常")
    report.mkdir(parents=True,exist_ok=False)
    status="REVIEW" if problems else "PARTIAL" if missing else "PASS"
    note=["# PG200 同机位采集自检","",f"状态为 **{status}**，合格 {len(entries)} 组，异常 {len(problems)} 组。",
        "标定沿用移交的 640×480 双目参数。未在本机重新标定。未读取盲测数据。",
        "OSV8 只有帧号与行号。没有应用层 CRC、精确行差和曝光读回证明。",
        "","| 文件夹 | 类别 | 实测距离 mm | 最大帧间变化 |","|---|---|---:|---:|"]
    for item in entries:
        note.append("| {folder} | {split} | {distance} | {max_change} |".format(**item))
    if missing:note.extend(["","待补组数为 "+str(missing)])
    for folder,err in problems:note.extend(["",folder+" 未纳入，原因是 "+err])
    if problems:note.extend(["","其他合格组可先交付。请保留异常组原件，补拍后另存新组。"])
    saved=report/"CAPTURE_AUDIT_REPORT.md"
    saved.write_text("\n".join(note)+"\n",encoding="utf8")
    print("审核",status,saved,dict(counts),"待补",missing)
    if problems:print("未纳入的异常组",problems)
    need(entries,"没有合格的开发或空桌数据")
    forms=report/"index.json"
    forms.write_text(json.dumps(dict(status=status,cases=entries,counts=dict(counts),missing=missing,
         rejected=len(problems),blind_evaluated=False,profile=cfg['fit_sha256']),indent=2,ensure_ascii=False),encoding="utf8")
    for rel,digest in hashes.items():
        need(sha(payload(root/rel))==digest,"审核期间文件变化 "+rel)
    (report/"DEV_FILES_SHA256.json").write_text(json.dumps(hashes,sort_keys=True,indent=2)+"\n",encoding="utf8")
    # Only numbers and fixed strings below. Do not export labels or names.
    public=root/"verification/teammate_field_kit/submissions"
    need(public.resolve()==public,"提交目录异常")
    public.mkdir(exist_ok=True)
    out=public/("field_"+name+".md")
    lines=["# 同一套双摄采集进度","","Refs #1","",
           "VGA 640×480 · OSV8 · 每组连续 8 对原图。",
           "本次为开发与空桌数据完整性自检。盲测未评估，尺寸精度待验收。",
           "",f"自检 **{status}**，合格 {len(entries)} 组，异常 {len(problems)} 组。",
           "","| 类别 | 通过组数 | 待补 |","|---|---:|---:|"]
    for band,label in (("empty","空桌"),("near","0.35～0.50 m"),("1000","1 m"),
                       ("2000","2 m"),("3000","3 m"),("other","其他距离")):
        lines.append(f"| {label} | {counts[band]} | {missing.get(band,0)} |")
    with out.open("x",encoding="utf8",newline="\n") as f:f.write("\n".join(lines)+"\n")
    print("已保存本地明细，未上传。公开 PR 仅提交下列摘要，原图与盲测留在队内。")
    print("git add -- "+out.relative_to(root).as_posix())
    return out,report
