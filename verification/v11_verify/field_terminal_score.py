"""Join a sealed terminal diagnostic to ruler labels only after prediction.

The CSV is produced by field_receipts using only measured development and
empty groups. The private partition has no role in this development check.
"""
import argparse,csv,math,re
from dev_pixels import store,get,sha,stamp,require,Path
from field_receipts import session,local
from field_terminal_predict import versions,METHODS

LIMITS={500:1.,1000:1.5,2000:2.,3000:3.}


def metric(row,observed):
    if "reason" in observed:return {"reason":observed["reason"],"pass_all":False}
    target=[float(row[x+"_mm"]) for x in "LWH"]
    truth=target+[math.prod(target)/1.e3,float(row["dist_true_mm"])]
    estimate=[*observed["dims"],observed["volume_cm3"],observed["rig_range_mm"]]
    require(all(v>0. and math.isfinite(v) for v in truth+estimate),"nonphysical score")
    err=[100.*abs(x/y-1.) for x,y in zip(estimate,truth,strict=True)]
    cap=LIMITS[int(row["dist_tier_mm"])]
    return dict(estimate=estimate,truth=truth,rel_pct=err,pass_sides=max(err[:3])<cap,
                pass_all=max(err)<cap,limit_pct=cap)


def score(folder,prediction,audit):
    base=session(folder)
    require(re.fullmatch(r"terminals_\d{8}_\d{6}_\d{6}\.json",prediction) and
            re.fullmatch(r"\d{8}_\d{6}_\d{6}",audit),"report ID")
    f=local(base/"diagnostics"/prediction)
    src=local(base/"audit"/audit/"manifest_summary.csv")
    auditfile=local(src.with_name("index.json"))
    index=get(auditfile)
    require(index["manifest"]==sha(src) and index["measured_only"] and
            index["blind_opened"] is False,"unverified report")
    require(get(local(f.with_suffix(".seal.json")))==dict(sha256=sha(f),methods=list(METHODS)),
            "prediction digest mismatch")
    run=get(f)
    require(run["sources"]==versions() and run["accuracy_verified"] is False and
            run["development_only"] is True,"unsealed output")
    with src.open("r",encoding="utf-8-sig") as s:
        full=list(csv.DictReader(s))
    require(all(r["split"] in ("dev_tune","empty_ref") for r in full),"wrong input")
    table={r["meta_sha256"]:r for r in full}
    measured={k for k,t in table.items() if t["split"]=="dev_tune"}
    require(len(measured)==index["verified_development"] and
            measured<=set(run["rows"])<=set(table),"missing prediction or reference")
    values=[]
    for key,item in run["rows"].items():
        if key not in measured:continue
        row=table[key]
        values.append(dict(group=key,band_mm=int(row["dist_tier_mm"]),box=row["box_id"],
                     yaw=int(row["yaw_deg_note"]),**{k:metric(row,item[k]) for k in METHODS}))
    false={m:[k for k,v in run["rows"].items() if k not in measured and "dims" in v[m]] for m in METHODS}
    count={m:dict(candidates=sum("estimate" in row[m] for row in values),
                pass_all=sum(row[m]["pass_all"] for row in values),
                pass_sides=sum(row[m].get("pass_sides",False) for row in values),
                false_alarms=len(false[m])) for m in METHODS}
    path=base/"diagnostics"/("terminal_score_"+stamp()+".json")
    sig=store(path,dict(prediction=sha(f),audit=sha(auditfile),development_only=True,
                score_source=sha(Path(__file__)),methods=METHODS,counts=count,limits=LIMITS,
                measured_groups=len(values),empty_groups=len(run["rows"])-len(values),
                false_alarms=false,fields=["length_mm","width_mm","height_mm","volume_cm3","rig_mm"],
                rows=values))
    for r in values:
        print(r["group"][:10],r["box"],r["yaw"],*(p.get("reason") or [round(a,2) for a in p["rel_pct"]]
             for p in (r[m] for m in METHODS)))
    print(count)
    print(path.name,sig)


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder")
    cli.add_argument("prediction")
    cli.add_argument("audit")
    score(**vars(cli.parse_args()))
