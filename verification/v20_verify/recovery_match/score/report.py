"""Read only manually pinned, complete paired predictions. Never choose a model."""
import sys
from pathlib import Path
from hashlib import sha256
from statistics import median
from argparse import ArgumentParser
import json

HOME=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(HOME),str(HOME.parent)]
from rim_accelerate import budget
if __name__=="__main__":
    budget.LIMIT=298*budget.MIB
    budget.reserve()
from predict_pairs import version, folder, ARMS, PIN, d, publish, observations


def run(label, expected):
    path=folder(label)
    f=path/"prediction.json"
    raw=f.read_bytes()
    d.require(expected==sha256(raw).hexdigest() and path==f.resolve().parent
              and not (path/"score.json").exists(), "missing_seal_or_already_scored")
    r=json.loads(raw)
    d.require(r["source"]==version() and r["ref"]==PIN and observations.ungraded() and
              r["development_only"] is True and r["held_out"] is False and
              r["accuracy_verified"] is False and r["live"] is False and r["epoch"]==97
              and r["arms"]==list(ARMS) and len(r["rows"])==len(r["summary"])==27 and
              r["rows"].keys()==r["summary"].keys() and all(set(v)==set(ARMS) for v in r["rows"].values()),
              "invalid_paired_study")
    import grade
    d.require(Path(grade.__file__).resolve()==d.DRIVER/"grade.py", "wrong_grade")
    records=grade.evaluate(r["rows"],ARMS)
    table={}
    for name in ARMS:
        items=[s for s in records if s["role"]!="empty"]
        truth=[s for s in records if s["role"]=="measured"]
        limits={500:1.,1000:1.5,2000:2.,3000:3.}
        table[name]=dict(models=sum("dims" in r["rows"][v["source"]][name] for v in items),
            sides=sum(bool(v[name]["pass_sides"]) for v in items),
            volume=sum(max(v[name].get("rel_pct",[float("inf")])[:4])<limits[v["tier"]] for v in items),
            all5=sum(bool(v[name]["pass_all"]) for v in truth),
            empty_false=sum(bool(v[name]["false"]) for v in records if v["role"]=="empty"))
        print(name,table[name])
    timing={}
    for name in ARMS[1:]:
        paired=[x[name] for x in r["summary"].values() if x[name].get("exact")]
        subset=[row for row in paired if row["checks"]>1]
        for what,group in (("all",paired),("with_search",subset)):
            if not group:
                continue
            lhs=[v["original_ms"] for v in group]
            rhs=[v["fast_ms"] for v in group]
            key=name+"_"+what
            timing[key]=dict(n=len(group),first_fast=sum(v["first"]=="fast" for v in group),
                faster=sum(x>y for x,y in zip(lhs,rhs)),ms_before=median(lhs),ms_after=median(rhs),
                paired_delta_ms=median(x-y for x,y in zip(lhs,rhs)),
                paired_saving_pct=100*median(1-y/x for x,y in zip(lhs,rhs)))
            print(key,{k:round(v,3) for k,v in timing[key].items()})
    d.require(f.read_bytes()==raw and r["source"]==version(),"changed_input")
    sig=publish(path/"score.json",dict(source=r["source"],solver_sha256=expected,development_only=True,
                                     live=False,accuracy_verified=False,counts=table,timing=timing,
                                     script_sha256=sha256(Path(__file__).read_bytes()).hexdigest()))
    print("SCORE",label,sig)


if __name__=="__main__":
    ap=ArgumentParser(description=__doc__)
    ap.add_argument("label")
    ap.add_argument("expected")
    run(**vars(ap.parse_args()))
