"""Check dev poses against local empty references by stereo pixels and native support.

Open only empty_ref of the named reference sessions plus dev_tune of the
measured session. No ruler labels, dimensions, angle notes or scene presets
enter the matching or acceptance functions.
"""
import argparse
from itertools import combinations
from dev_pixels import Path,sha,stamp,store,require,cv2
from field_receipts import session,local
from hallway_audit import verify,excluded_empty
from hallway_replay import current,indices,recover,m,field
from geometry_v11 import field_reference as ref,field_support


def bursts(folder,branch):
    require(branch in ("empty_ref","dev_tune"),"unknown input")
    root=local(folder/branch)
    if not root.is_dir():return
    bound,geom,grid=current()
    _,cal=field.manifest()
    maps=indices(grid)
    cam=m.camera(geom)
    for group in sorted(root.iterdir()):
        if not group.is_dir():continue
        meta,hs=verify(group)
        if excluded_empty(group,meta,hs):continue
        require(meta["quality"]["strict_still"] and meta["camera"]==cam and
                meta["expected_pair_sha256"]==cal["fit_sha256"] and
                all(q["frame"]["cal"]==geom.wire.calib_id and
                    q["frame"]["epoch"]==geom.wire.epoch for q in meta["exposures"]),
                "other calibration or motion")
        yield hs,list(recover(group,meta,maps)),cam


def select(bank,frames,cam):
    features=ref.describe(frames)
    rows={}
    valid=[]
    for key,blank in bank.items():
        check=ref.registration(blank.features,features)
        rows[key]=check
        if not check["ok"]:continue
        try:_,verified=blank.check(frames,cam)
        except m.NUMERIC as e:
            check.update(ok=False,reason=str(e))
            continue
        rows[key]=verified
        valid.append((max(u["p90_px"] for u in verified["eyes"]),key))
    best=min(valid)[1] if valid else None
    # This estimate is an independent diagnostic. Never align, accept or
    # reject a background solely on the fitted angle or the position label.
    try:floor=field_support.estimate(frames,cam)[2]
    except m.NUMERIC as err:floor=dict(reason=str(err))
    return dict(matched=best,checks=rows,native_floor=floor)


def reference_pairs(bank):
    """Distinguish a consistent change of view from a noisy disparity fit."""
    rows=[]
    for (a,first),(b,second) in combinations(bank.items(),2):
        comparison=ref.registration(first.features,second.features)
        delta=second.floor[2]["down_deg"]-first.floor[2]["down_deg"]
        rows.append(dict(first=a,second=b,delta_down_deg=delta,**comparison))
    return rows


def write_summary(dest,record,signature):
    """A readable local record linked to the full pixel checks by SHA-256."""
    def angle(v):
        if "down_deg" not in v:return "未确认"
        return f'{v["down_deg"]:.2f}°'
    def eyes(v,field):
        def number(eye):
            if field not in eye:return "证据不足"
            x=eye[field]
            return f'{x[1]:+.2f}' if field=="shift_px" else f'{x:.2f}'
        return " / ".join(number(eye) for eye in v["eyes"])
    out=["# 空场与实物机位复核","",
         f'共 {record["eligible_development"]} 组尺量开发照片，其中 {record["accepted"]} 组有可复用的固定机位空场。没有读取盲测照片或尺量值。',
         "俯角由本组 8 帧硬件视差拟合，仅用于诊断。原始角度备注、尺量高度及双目标定均未改写。组号对应采集清单中元数据摘要的前 10 位。","",
         "| 开发组 | 估计俯角 | 可用空场 | 背景中位偏移 左 / 右 (px) | 地面支持格 前 / 后 4 帧 |",
         "|---|---:|---|---|---|"]
    for k,row in record["rows"].items():
        name=row["matched"]
        details="独立估计地面 | — | —"
        if name:
            proof=row["checks"][name]
            votes=" / ".join(str(x["confirmed"]) for x in proof["halves"])
            details=f'{name[:10]} | {eyes(proof,"median_px")} | {votes}'
        out.append(f'| {k[:10]} | {angle(row["native_floor"])} | {details} |')
    out+=["","仅当两眼均有分布足够广的背景对应点，中位偏移小于 0.5 px、P90 小于 1.25 px，且前后 4 帧地面均独立通过时，才允许复用空场。其余组不做直接背景相减。","",
          "## 空场之间的相对变化","",
          "向下为正，图像位移是原图背景对应点的纵向中位数。相同角度不能说明机位相同，位置变化的物理原因也不能仅凭图像确定。","",
          "| 空场一 | 空场二 | 俯角一 | 俯角二 | 纵移 左 / 右 (px) | 两眼背景均对齐 |",
          "|---|---|---:|---:|---|---|"]
    floors=record["reference_floors"]
    for pair in record["reference_pairs"]:
        a,b=pair["first"],pair["second"]
        out.append(f'| {a[:10]} | {b[:10]} | {angle(floors[a])} | {angle(floors[b])} | '
                   f'{eyes(pair,"shift_px")} | {"是" if pair["ok"] else "否"} |')
    out+=["",f'原始检测记录 [{dest.name}]({dest.name}) 的 SHA-256 为 `{signature}`。']
    with dest.with_suffix(".md").open("x",encoding="utf-8") as fp:
        fp.write("\n".join(out)+"\n")


def main(measured,reference):
    cv2.setNumThreads(1)
    target=session(measured)
    used=[Path(f) for f in (__file__,ref.__file__,field_support.__file__)]
    source={p.name:sha(p) for p in used}
    bank={}
    failed={}
    for folder in dict.fromkeys((session(reference),target)):
        for key,frames,cam in bursts(folder,"empty_ref"):
            require(key not in bank and key not in failed,"duplicated reference")
            try:bank[key]=ref.Reference(frames,cam)
            except m.NUMERIC as err:failed[key]=str(err)
    table={}
    for key,frames,cam in bursts(target,"dev_tune"):
        require(key not in table,"duplicated group")
        report=select(bank,frames,cam)
        table[key]=report
        name=report["matched"]
        if name:
            evidence=report["checks"][name]
            print(key[:9],name[:9],[round(i["median_px"],3) for i in evidence["eyes"]],
                  [a["confirmed"] for a in evidence["halves"]])
        else:print(key[:9],"no_static_reference")
    require(table and source=={p.name:sha(p) for p in used},"empty run or changed source")
    dest=local(target/"diagnostics"/("registration_"+stamp()+".json"))
    record=dict(eligible_development=len(table),accepted=sum(bool(v["matched"]) for v in table.values()),
                references=list(bank),rejected_references=failed,sources=source,rows=table,
                reference_floors={k:b.floor[2] for k,b in bank.items()},reference_pairs=reference_pairs(bank),
                accuracy_verified=False,development_only=True)
    signature=store(dest,record)
    write_summary(dest,record,signature)
    print(record["accepted"],"/",record["eligible_development"],dest.name,signature)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("measured")
    parser.add_argument("reference")
    main(**vars(parser.parse_args()))
