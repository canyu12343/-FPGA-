"""Score sealed analytical renderings. Keep remeasurement separate from position tracking."""
import argparse
import re
from collections import Counter,defaultdict
from dev_pixels import ROOT, sha, Path, np, require, get, store
from handling_score import target, TARGET
from range_stream import folder
from handling_stream import POS,TOTAL

OUT=ROOT/".sim_out/v11"


def marker(path):
    require(path.resolve()==path and path.parent==OUT and re.fullmatch(r"course_\d{8}_\d{6}_\d{6}\.json",path.name),
            "bad path")
    data=get(path)
    require(data["development_only"] and data["synthetic"] and data["epoch"]==95 and
            len(data["rows"])==TOTAL and data["files"]["motion_course.py"]==
            sha(Path(__file__).with_name("motion_course.py")), "solver mismatch")
    for k,row in enumerate(data["rows"]):
        summary=folder("Handle1")/("group_%02d"%k)/"summary.json"
        require(sha(summary)==row["receipt"],"wrong input")
        meta=get(summary)
        require(meta["k"]==k and meta["inputs"]["camera"]==row["cam"] and
                ("xyz" in row["initial"])==("pairs" in row),"missing run")
        if "pairs" in row:require([p["index"] for p in row["pairs"]]==list(range(16,42)),"truncated")
    return data


def stats(seq):
    active=[r for r in seq if r.get("yes")]
    hits=[r for r in active if r.get("given")]
    def q(vals):
        return np.percentile(vals,[50,90,100]).round(4).tolist() if vals else None
    def count(key):
        return sum(int(r.get(key,0)) for r in active)
    return dict(total=len(active),outputs=len(hits),miss=len(active)-len(hits),
                negative=len(seq)-len(active),wrong=sum(not r["yes"] and r["given"] for r in seq),
                expected_hull=any("dims" in r for r in hits),sides=count("pass3"),all5=count("pass5"),
                range=count("range"),bad_center=count("bad_center"),
                center_mm=q([r["center"] for r in hits]),center_percent=q([r["center_percent"] for r in hits]),
                time_ms=q([r["ms"] for r in active if r["ms"] is not None]),
                misses=dict(Counter(r.get("reason","unavailable") for r in active if not r["given"])))


def score(p):
    path=OUT/p
    evidence=sha(path)
    run=marker(path)
    rows=defaultdict(list)
    def add(label,idx,meta,v,ms=None):
        cam=meta["cam"]
        expected=target(group,idx,False,cam)
        row=dict(group=group,index=idx,yes=expected is not None,given="xyz" in v,
                 ms=ms,reason=v.get("reason","unavailable"))
        if expected:
            truth,z=expected
            limit=TARGET[z]
            row["distance"]=z
            if row["given"]:
                xyz=np.asarray(v["xyz"],float)
                delta=np.linalg.norm(xyz-truth["center"])
                dist=np.linalg.norm(xyz-np.array([cam["baseline_mm"]/2.,0.,0.]))
                pct=100.*delta/truth["center_range"]
                row.update(center=float(delta),center_percent=float(pct),
                           bad_center=bool(pct>=limit),range=bool(abs(100.*(dist/truth["center_range"]-1.))<limit))
                if "dims" in v:
                    ratio=np.asarray(v["dims"])/truth["size"]
                    side=np.max(abs(100.*(ratio-1.)))<limit
                    row.update(dims=v["dims"],pass3=bool(side),
                               pass5=bool(side and row["range"] and abs(100.*(ratio.prod()-1))<limit))
        rows[label].append(row)
    for group,m in enumerate(run["rows"]):
        add("initial",15,m,m["initial"])
        add("new_static",39,m,m["rest"])
        by_index={pair["index"]:pair for pair in m.get("pairs",[])}
        for j in range(16,42):
            pair=by_index.get(j,{})
            period="slide" if j<=31 else "rest" if j<=39 else "clear"
            for key in ("local","track"):
                measure=pair.get(key,{})
                if key=="track":require("dims" not in measure,"inherited dimensions")
                add(period+"_"+key,j,m,measure,pair.get(key+"_ms"))
    report={key:stats(seq) for key,seq in rows.items()}
    bins={key:{str(z):stats([r for r in seq if r.get("distance")==z]) for z in TARGET}
          for key,seq in rows.items() if not key.startswith("clear")}
    require(report["initial"]["total"]==POS and report["slide_local"]["total"]==16*POS and
            report["clear_track"]["negative"]==TOTAL*2 and sha(path)==evidence,"counts")
    result=path.with_name(path.stem+"_report.json")
    require(not result.exists(),"output exists")
    store(result,dict(synthetic=True,development_only=True,source=evidence,scorer=sha(Path(__file__)),
                      metrics=report,by_distance=bins,rows=dict(rows)))
    print("key  output  / total    false / neg    sides  all5   range   center mm P50/P90/max")
    for key,s in report.items():
        print(key,s["outputs"],s["total"],s["wrong"],s["negative"],s["sides"],s["all5"],
              s["range"],s["center_mm"])
    print(result.name,sha(result))


if __name__=="__main__":
    arg=argparse.ArgumentParser()
    arg.add_argument("receipt")
    score(arg.parse_args().receipt)
