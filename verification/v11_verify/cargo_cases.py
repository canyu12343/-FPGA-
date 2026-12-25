"""Test XYZ-only location. Seal before first-hit scoring. No camera access."""
from collections import Counter
from pathlib import Path
import argparse
import re
import time
import surface_audit as audit
from surface_frontiers import (CAM, RESULTS, ROOT, np, cv2, sha, get, store, require, stamp,
    capacity, rig, checked, base, resolve, trial_path, xyz, CODE, digest)
from geometry_v11.studio import cargo_points as cargo, surface_slot


def files():
    require(cargo.connect(),"compile cargo")
    return [Path(__file__),Path(cargo.__file__),cargo.SOURCE,cargo.SO,
            Path(surface_slot.__file__),Path(xyz.__file__),Path(audit.__file__)]


def sources(folder,report):
    alt={p.relative_to(ROOT).as_posix():sha(p) for p in files()}
    return dict(source=alt,reference=base.versions(folder),chip=report,
                receipt=sha(RESULTS/report) if report else None)


def one(q,c,buf,cam=CAM):
    start=time.perf_counter()
    out=cargo.observe(q,c,buf,cam)
    return dict(out,ms=(time.perf_counter()-start)*1000.,metric_sha=digest(buf))


def predict(folder,report):
    before=sources(folder,report)
    traces,entries=audit.source(report,folder) if report else (None,base.table(folder))
    coeff=xyz.coefficients(CAM)
    records=[]
    for (i,k),e in entries.items():
        if not report and k:continue
        if len(records)%8==0:capacity()
        src=folder/f"case_{i:02d}_{k}"/"codes.bin"
        require(src.resolve()==src and sha(src)==e["codes"],"matching digest")
        frames=np.fromfile(src,CODE).reshape(8,480,640)
        rows=[]
        for j in range(0 if report else 7,8):
            f=frames[j]
            q,c=f["disp_q"],f["conf"]
            if report:buf=checked(f,traces[i,k][j]["payload"])
            else:buf=xyz.reference(q,c,coeff).tobytes()
            rows.append(dict(frame=j,**one(q,c,buf)))
        records.append(dict(index=i,exposure=k,rows=rows))
        if len(records)%16==0:print(len(records),flush=True)
    require(before==sources(folder,report),"changed executable")
    dest=RESULTS/("cargo_model_"+stamp()+".json")
    seal=store(dest,dict(source=before,records=records,synthetic=True,hardware=False))
    print(dest.name,seal,flush=True)
    return dest.name


def results(data):
    totals=Counter()
    bad,offsets,down,rise,ms=[],[],[],[],[]
    for w,t in data:
        totals["frames"]+=1
        floor=t.get("floor")
        ms.append(t["ms"])
        if floor:
            totals["have_floor"]+=1
            angle=np.degrees(np.arccos(np.clip(-w["up"]@floor["down"],-1.,1.)))
            down.append([float(angle),abs(w["high"]-floor["height_mm"])])
        totals[t["cause"]]+=1
        if not t["available"]:continue
        if not w["positive"]:
            totals["control_"+w["mode"]]+=1
            continue
        err=audit.ray_errors(w,{"slot":t["record"]})
        if err is None:
            totals["outside"]+=1
            bad.append(w["index"])
            continue
        totals["hits"]+=1
        if err[1]<1.:totals["within_1"]+=1
        if err[1]<3.:totals["within_3"]+=1
        offsets.append(err)
        rise.append(t["rise_mm"])
    return dict(counts=dict(totals),nonhits=bad,
        angle_height_abs=audit.error_stats(down),xyz_z_pct_dpix=audit.error_stats(offsets),
        process_ms=audit.error_stats(ms))


def score(folder,report,name):
    require(re.fullmatch(r"cargo_model_\d{8}_\d{6}_\d{6}\.json",name),"record")
    src=RESULTS/name
    a=get(src)
    records=a["records"]
    require(src.resolve()==src and a["source"]==sources(folder,report)
        and a["synthetic"] and not a["hardware"] and
        [(r["index"],r["exposure"]) for r in records]==
            [(i,p) for i,p in rig.schedule() if report or not p] and
        all([v["frame"] for v in r["rows"]]==list(range(0 if report else 7,8))
            for r in records),"missing evaluation cases")
    all_rows=[(rig.world(r["index"]),t) for r in records for t in r["rows"]]
    ok=[p for p in all_rows if p[0]["positive"]]
    stats={"positive":results(ok),"control":results([p for p in all_rows if not p[0]["positive"]])}
    stats.update({str(k):results([p for p in ok if p[0]["band"]==j]) for j,k in enumerate(rig.RANGE)})
    stats.update({m:results([p for p in ok if p[0]["mode"]==m]) for m in rig.MATERIAL})
    for key,s in stats.items():
        print(key,s["counts"])
        if key=="positive":
            for k,v in s.items():
                if k not in ("counts","nonhits"):print(k,v)
    dest=RESULTS/("cargo_score_"+stamp()+".json")
    print(dest.name,store(dest,dict(stats=stats,source=name,seal=sha(src),
                                chip_verified=bool(report),synthetic=True,physical=False)))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("build")
    p.add_argument("run")
    p.add_argument("--rtl")
    p.add_argument("--score")
    a=p.parse_args()
    cv2.setNumThreads(1)
    d=resolve(trial_path(a.build),a.run)
    if a.rtl:audit.source(a.rtl,d)
    score(d,a.rtl,a.score or predict(d,a.rtl))
