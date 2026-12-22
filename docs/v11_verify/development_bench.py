"""One-way interface from approved development replay to sealed prediction and scoring.

Prediction implementations receive only the frozen sensor frames, calibrated
pinhole constants and a prior prediction made from those same pixels. They
cannot choose cases. Only scoring reads the dimension and distance table.
"""
from collections import Counter
from pathlib import Path
import re
import time
from dev_pixels import ROOT, get, store, sha, require, stamp, cv2, np
import joint_predict as jp
from studio_history import JOINT_PRED, JOINT_SHA
from geometry_v11 import measure


def path(name):
    require(re.fullmatch(r"[a-zA-Z0-9_]+(?:\.seal)?\.json",name) is not None,"invalid result name")
    return jp.local(jp.session(jp.SESSION)/"diagnostics"/name)


def versions(sources):
    src = set(sources)|{Path(__file__)}
    return dict(initial_sha=JOINT_SHA,prior=jp.versions(),
                experiment={p.relative_to(ROOT).as_posix():sha(p) for p in sorted(src)})


def check(item,cam):
    if "dims" not in item:
        require(bool(item.get("reason")),"missing failure reason")
        return
    geom = measure.geometry(item["dims"],item["corners"],cam,item["xyz"])
    require("reason" not in item and item["accuracy_verified"] is False and
            all(np.allclose(item[k],geom[k]) for k in
                ["dims","volume_cm3","xyz","left","right","rig_range_mm"]),"geometry changed")


def predict(prefix,methods,runner,sources):
    cv2.setNumThreads(1)
    pre = versions(sources)
    require(sha(path(JOINT_PRED))==JOINT_SHA,"input seal")
    base = get(path(JOINT_PRED))
    require(base["source"]==jp.versions() and base["development_only"] and
            not base["blind_opened"] and len(base["rows"])==27,"input boundary")
    rows,counts = {},Counter()
    begin = time.monotonic()
    for key,frames,cam,_ in jp.roster():
        prior = base["rows"][key]
        digest = jp.previous.first.data_hash(frames)
        require(digest==prior["sensor_sha256"] and key not in rows and len(frames)==8 and
                all(not f.flags.writeable for f in frames),"altered input")
        start = time.perf_counter()
        values = runner(frames,cam,prior)
        ms = (time.perf_counter()-start)*1000.
        require(jp.previous.first.data_hash(frames)==digest,"pixels changed")
        for name in methods:
            check(values[name],cam)
            counts[name] += int("dims" in values[name])
        rows[key] = dict(values,sensor_sha256=digest,ms=ms)
        if len(rows)%5==0:
            print(len(rows),round(time.monotonic()-begin,1),dict(counts),flush=True)
    require(set(rows)==set(base["rows"]) and pre==versions(sources),"input or version change")
    target = path(prefix+"_fit_"+stamp()+".json")
    digest = store(target,dict(rows=rows,methods=methods,source=pre,development_only=True,
                               blind_opened=False,accuracy_verified=False))
    store(path(target.stem+".seal.json"),dict(sha256=digest,methods=methods))
    print(target.name,digest,dict(counts),flush=True)
    return target.name


def score(prefix,methods,filename,sources):
    from joint_score import sealed,lab
    require(re.fullmatch(re.escape(prefix)+r"_fit_\d{8}_\d{6}_\d{6}\.json",filename),"prediction ID")
    target = path(filename)
    digest = sha(target)
    proof = get(path(target.stem+".seal.json"))
    require(proof==dict(sha256=digest,methods=list(methods)),"wrong prediction")
    data = get(target)
    require(data["source"]==versions(sources) and data["development_only"] and
            not data["accuracy_verified"] and not data["blind_opened"] and
            data["methods"]==list(methods),"source change")
    initial,early,table,sizes,empty,origin = sealed(JOINT_PRED)
    records = data["rows"]
    require(set(records)==set(initial) and all(initial[k]["sensor_sha256"]==r["sensor_sha256"]
            for k,r in records.items()),"sensor inputs changed")
    rows = []
    for key,r in records.items():
        if key in empty:
            continue
        if key in early:
            tier,obj,_ = early[key]["key"]
            scores = {tag:lab.dimensional(tier,sizes[obj],r[tag]) for tag in methods}
            role = "earlier"
        else:
            tier = int(table[key]["dist_tier_mm"])
            scores = {tag:lab.score_item(table[key],r[tag]) for tag in methods}
            role = "measured"
        rows.append(dict(id=key,tier_mm=tier,partition=role,ms=r["ms"],**scores))
    summary = {}
    for role in ["measured","earlier"]:
        subset = [row for row in rows if row["partition"]==role]
        summary[role] = {}
        for tag in methods:
            s = lab.summarized(subset,[records[k] for k in sorted(empty)],tag)
            summary[role][tag] = s
            print(role,tag,s["candidates"],s["pass_sides"],s.get("pass_all"),s["false"],
                  lab.fmt(s.get("median_pct",[])))
    origin.update(prediction=filename,prediction_sha=digest,score=sha(Path(__file__)))
    out = path(prefix+"_comparison_"+stamp()+".json")
    print(out.name, store(out,dict(summary=summary,rows=rows,sources=origin,development_only=True,
                                   accuracy_verified=False,blind_opened=False)))
    return out.name
