"""Read only the approved development partition and anonymous count receipts.

Never walks the private holdout tree or a mixed table. Rows are written
to a new local report revision. No photo or operator measurement for Git.
"""
from collections import Counter
import argparse,math,json,io,csv,re
from pathlib import Path
from field_intake import BANDS,GOAL,FIELDS,label,totals,derived
from hallway_audit import local,verify,require,RESULTS,sha,cv2,np,excluded_empty
from hallway_replay import recover,indices
from dev_pixels import stamp,store
from check_live_alignment import field,m
from live_binding import current


def session(name):
    require(bool(re.fullmatch(r"hallway_\d{8}_\d{6}",name)),"invalid field session")
    p=local(RESULTS/name)
    require(p.is_dir(),"missing session")
    return p


def read(p):
    return json.loads(local(p).read_bytes())


def checked_label(group,meta,digest):
    stamp_=read(group/"sealed.json")
    p=local(group/"ruler.json")
    manifest=local(group/"manifest_summary.csv")
    require(stamp_==dict(meta=digest,reference=sha(p),manifest=sha(manifest),pairs=8,crc_verified=True),
            "incorrect seals")
    info=read(p)
    require(info["split"]=="dev_tune" and info["meta_sha256"]==digest and
            info["folder"]==group.name and info["box_id"]==meta["box_id"] and
            info["dist_tier_mm"]==meta["nominal_range_mm"] and
            info["yaw_note"]==meta["nominal_yaw_deg"] and info["setup"]==meta["setup"],
            "label does not identify this development group")
    truth=info["ruler_gt_mm"]
    values=[truth[k]/10. for k in "LWH"]
    expected=label("dev_tune",info["dist_tier_mm"],info["box_id"],values,
            info["camera_height_mm"]/10.,info["ground_center_mm"]/10.,
            info["yaw_note"],info["surface_type"],info["light"],info["setup"],
            "" if info["pitch_deg"] is None else str(info["pitch_deg"]))
    for k,v in expected.items():
        if type(v) is float:
            require(math.isclose(info[k],v,abs_tol=.001),"ruler mismatch")
        else:require(info[k]==v,"changed operator label")
    rows=list(csv.DictReader(io.StringIO(manifest.read_text(encoding="utf-8-sig"))))
    require(rows==[{k:str(v) if v is not None else "" for k,v in dict(info,**truth).items() if k in FIELDS}],
            "incorrect CSV")
    patch=local(group.parent.parent/"corrections"/(digest+".json"))
    if patch.exists():
        adjustment=read(patch)
        y=adjustment["corrected_yaw_deg"]
        require(adjustment["schema"]=="field-operator-yaw.v1" and adjustment["split"]=="dev_tune"
                and adjustment["source"]=="operator" and adjustment["meta_sha256"]==digest
                and adjustment["ruler_sha256"]==sha(p) and adjustment["original_yaw_deg"]==info["yaw_note"]
                and type(y) is int and -90<=y<=90 and adjustment["reason"],"invalid operator amendment")
        info=dict(info,yaw_note=y,correction_sha256=sha(patch))
    return info


def check_means(group,meta,frames):
    means=derived([(None,f) for f in frames])
    require(set(means)==set(meta["derived"]),"derived set")
    for name,expect in means.items():
        p=local(group/"derived"/name)
        require(sha(p)==meta["derived"][name],"mean hash")
        def image(blob):return cv2.imdecode(np.frombuffer(blob,"u1"),cv2.IMREAD_UNCHANGED)
        require(np.array_equal(image(p.read_bytes()),image(expect)),"mean pixels")


def expect_new(meta,seen,copies):
    signature=tuple(sorted(meta["images"].items()))
    require(signature not in copies,"duplicate group")
    copies.add(signature)
    for x in meta["exposures"]:
        f=x["frame"]
        t=(f["epoch"],f["cal"],int(f["tick"]),f["id"],f["crc"])
        require(t not in seen,"repeated exposure")
        seen.add(t)

def scan(measured,reference,geom,cal,maps,*,excluded=None):
    rows=[];seen=set();copies=set()
    sources=[(folder,"empty_ref") for folder in dict.fromkeys((reference,measured))]
    for folder,split in [*sources,(measured,"dev_tune")]:
        branch=local(folder/split)
        if not branch.is_dir():continue
        for group in sorted(branch.iterdir()):
            if not group.is_dir():continue
            meta,digest=verify(group)
            require(meta["quality"]["strict_still"] and meta["expected_pair_sha256"]==cal["fit_sha256"] and
                    meta["camera"]==m.camera(geom) and
                    all(e["frame"]["cal"]==geom.wire.calib_id and
                        e["frame"]["epoch"]==geom.wire.epoch for e in meta["exposures"]),"invalid rig")
            expect_new(meta,seen,copies)
            frames=list(recover(group,meta,maps))
            require(len(frames)==8,"incomplete")
            if excluded_empty(group,meta,digest):
                entry=local(folder/"exclusions"/(digest+".json"))
                if excluded is not None:excluded[digest]=sha(entry)
                continue
            item=dict(case_dir=group.relative_to(RESULTS).as_posix(),
                 kind=meta["scene_kind"],split=split,res="640x480",setup=meta["setup"],
                 meta_sha256=digest,first=meta["source_ids"][0],last=meta["source_ids"][-1],
                 luma_L=round(np.mean(meta["quality"]["mean_gray"],0)[0],3),
                 luma_R=round(np.mean(meta["quality"]["mean_gray"],0)[1],3),crc_errors=0)
            if split=="dev_tune":
                info=checked_label(group,meta,digest)
                check_means(group,meta,frames)
                item.update(box_id=info["box_id"],dist_tier_mm=info["dist_tier_mm"],
                    dist_true_mm=info["dist_true_mm"],L_mm=info["ruler_gt_mm"]["L"],
                    W_mm=info["ruler_gt_mm"]["W"],H_mm=info["ruler_gt_mm"]["H"],
                    surface=info["surface_type"],light=info["light"],yaw_deg_note=info["yaw_note"],
                    original_yaw_deg=meta["nominal_yaw_deg"],correction_sha256=info.get("correction_sha256",""),
                    pitch_deg=info["pitch_deg"],ground_center_mm=info["ground_center_mm"],
                    camera_height_mm=info["camera_height_mm"],ruler_sha256=sha(group/"ruler.json"))
            rows.append(item)
    return rows


def deficits(counts):
    return {k:[max(0,n-counts[k,b]) for b,n in zip(BANDS,GOAL[k])] for k in GOAL}


def publish(dest,rows,cal,counts,*,excluded=None,known_objects=False):
    nref=sum(r["split"]=="empty_ref" for r in rows)
    dev=[r for r in rows if r["split"]=="dev_tune"]
    need=deficits(counts)
    require(all(sum(x["dist_tier_mm"]==b for x in dev)==counts["dev_tune",b] for b in BANDS),
            "anonymous receipt count does not match measured development groups")
    complete=nref>=2 and not any(any(a) for a in need.values())
    lighting={x["light"] for x in dev}
    surfaces={x["surface"] for x in dev}
    counts_text=["| 档位 | 已核开发 | 缺开发 | 独立保存回执 | 缺盲测 |","|---|---:|---:|---:|---:|"]
    for j,b in enumerate(BANDS):
        counts_text.append(f"| {b} mm | {counts['dev_tune',b]} | {need['dev_tune'][j]} | {counts['blind_eval',b]} | {need['blind_eval'][j]} |")
    summary="数量达标" if complete else "仍有缺项"
    lines=["# 走廊双目尺量采集独立核验","","**"+summary+"**。只确认采集完整性。没有进行盲测评分。","",
           f"使用同一装置的 VGA 标定，拟合 {cal['train']} 组，留验 {cal['heldout']} 组。双目 RMS {cal['rms']:.4f} px，基线 {cal['baseline_mm']:.4f} mm，留验垂直误差 P95 {cal['p95_vertical_px']:.4f} px。",
           "本机 OSC9 直收。仅扫描指定会话的 empty_ref、带尺量的 dev_tune 和匿名数量回执。按原始网格重建整帧校验码。",
           f"空场复核 {nref} 组。开发复核 {len(dev)} 组。每组 8 对原图，均有同帧硬件 Q6 和可信度。尺度和俯角均依赖现场记录。",
           "独立保存由操作者完成，每张回执只代表写入时完成 8 帧校验，没有检查保管人之后的文件状态。","",
           *counts_text,"","## 范围限制","",
           "双镜头中点正下方至箱底中心的地面距离为 r，镜头离地高度为 h，竖直箱高为 H。中心距离用 hypot(r, h − H/2) 计算。没有用 FPGA 读数替代尺量。",
           "相机位置和俯角为操作员分组标记。支架可能滑动，同名机位也要双眼背景配准和原生深度复核后才能共用空场。",
           "距离档位按现场选择记录，实际距离见清单。档位不等于恰好达到赛题起点、终点或特定误差线。",
           "该清单不含未尺量的早期箱体、盲测文件名、盲测尺寸或原图。盲测只验证未见摆放，无全新物体承诺。","",
           "开发材质记录为 "+("、".join(sorted(surfaces)) or "尚无")+"。开发光照为 "+("、".join(sorted(lighting)) or "尚无")+"。"]
    amendments=sum(bool(u.get("correction_sha256")) for u in dev)
    if known_objects:
        lines.append("现场沟通中披露过部分封存实物的尺寸。评价范围限定为已知实物的新图像与新摆位。不得据此构建尺寸先验，也不能声称是尺寸完全未知的盲测。")
    if excluded:
        lines.append(f"另有 {len(excluded)} 组空场仍含实物，仅核验完整性，已排除，不计开发也不作空场。原件和排除记录在本地保留。")
    if amendments:
        lines.append(f"有 {amendments} 组包含操作员确认的角度更正。以清单 yaw_deg_note 为准，original_yaw_deg 为原值，correction_sha256 绑定独立更正文件。原图、标签文件及目录名均未改写。")
    if not {"正常","较亮","较暗"}<=lighting:
        lines.append("开发组未覆盖完整明暗变化。不得用软件调整亮度冒充补拍。")
    if dev:
        missing=sorted({r["setup"] for r in dev}-{r["setup"] for r in rows if r["split"]=="empty_ref"})
        if missing:lines.append("以下机位没有独立空场记录，不能直接相减。"+"、".join(missing))
    lines+=["","## 本地核验摘要","","每条开发记录核对相机、帧号和时间、运动、16 张原图、8 份硬件深度、均值图、预览和独立尺量标签。空场记录只核对原图与硬件载荷。"]
    stream=io.StringIO(newline="")
    csvout=csv.DictWriter(stream,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
    csvout.writeheader();csvout.writerows(rows)
    dest.mkdir(exist_ok=False,parents=True)
    table=dest/"manifest_summary.csv"
    with table.open("xb") as f:f.write(stream.getvalue().encode("utf-8-sig"))
    proof=store(dest/"index.json",dict(anonymous_receipts={k:[counts[k,b] for b in BANDS] for k in GOAL},
                empty=nref,excluded_empty=excluded or {},missing=need,verified_development=len(dev),manifest=sha(table),
                measured_only=True,calibration=cal["fit_sha256"],blind_opened=False,
                known_objects=known_objects,accuracy_verified=False))
    lines+=["","本地清单 SHA-256 `"+sha(table)+"`","", "本地索引 SHA-256 `"+proof+"`"]
    with (dest/"CAPTURE_AUDIT_REPORT.md").open("x",encoding="utf-8") as out:
        out.write("\n".join(lines)+"\n")
    return summary,nref,len(dev),need

def audit(measured,reference,known_objects=False):
    main=session(measured)
    other=session(reference)
    cv2.setNumThreads(1)
    _,cal=field.manifest()
    _,geom,grid=current()
    counts=totals(main)
    excluded={}
    data=scan(main,other,geom,cal,indices(grid),excluded=excluded)
    require(totals(main)==counts,"capture ongoing, repeat after the last shot")
    dest=main/"audit"/stamp()
    require(dest.resolve()==dest,"redirected audit")
    print(publish(dest,data,cal,counts,excluded=excluded,known_objects=known_objects))
    print(dest)


if __name__=="__main__":
    cmd=argparse.ArgumentParser(description=__doc__)
    cmd.add_argument("measured",help="new operator session")
    cmd.add_argument("reference",help="session containing the empty groups")
    cmd.add_argument("--known-objects",action="store_true",
                     help="disclose prior knowledge of object sizes without entering them")
    audit(**vars(cmd.parse_args()))
