"""Build one local, photo-free review of a qualified workstation trial.

No discovery of private data or frame downloads. The report is a snapshot;
serial and timing receipts and development ledgers have separate identities.
"""
import argparse
import json
from pathlib import Path
import re
import numpy as np
from dev_pixels import RESULTS,require,sha,get,stamp
import review_history as history
import contact_history as contact
import cloud_postroute
import power_optics
import challenge_history


def directory(prefix,name):
    require(re.fullmatch(prefix+r"_\d{8}_\d{6}_\d{6}",name),"trial name")
    d=RESULTS/name
    require(d.is_dir() and d.resolve()==d,"trial scope")
    return d


def geometry():
    summary,extra=history.records()
    support,checks=contact.records((summary,extra))
    items,cases,table=history.old.comparison()
    order=sorted(items,key=lambda k:(
        {"measured":0,"earlier":1,"empty":2}[cases.get(k,{}).get("partition","empty")],
        cases.get(k,{}).get("tier_mm",0),k))
    out=[]
    for i,k in enumerate(order):
        m=history.old.brief(k,cases.get(k),i)
        review,result=extra.pop(m["ref"])
        require(items[k]["sensor_sha256"]==review["sensor_sha256"] and
                ((m["partition"]=="empty")==(result is None)),"sample identity")
        if result:
            require(m["partition"]==result["partition"] and result["tier_mm"]==m["tier"],"tier")
        def entry(obj,stats):
            if "dims" not in obj:
                return None
            valid=stats.get("signed_pct")
            require(valid is not None and np.allclose(np.abs(valid),stats["rel_pct"]),"relative error")
            require(np.allclose(np.sort(obj["dims"][:2]),sorted(np.multiply(stats["truth"][:2],
                    np.add(1.,np.divide(valid[:2],100.)))),atol=.01),"dimensions")
            return dict(dims=sorted(obj["dims"][:2],reverse=True)+[obj["dims"][2]],
                        pass3=bool(stats["pass_sides"]),error=valid)
        baseline=entry(review["initial"],result and result["initial"])
        update=entry(review["review"],result and result["review"])
        alt,scored=checks.pop(m["ref"])
        a=entry(alt["support"],scored and scored["support"])
        w=entry(alt["walls"],scored and scored["walls"])
        out.append(dict(n=i,tier=m["tier"],set=m["partition"],first=baseline,review=update,
                        support=a,walls=w,kind=contact.method(alt["support"]),
                        applied=review["review"].get("review",{}).get("applied")))
    require(len(out)==27 and not extra and sum(bool(a["review"]) for a in out)==19 and
            all(not a["review"] for a in out if a["set"]=="empty"),"ledger")
    comparison={}
    for name in ("measured","earlier"):
        comparison[name]={k:summary[name][k] for k in ("initial","review")}
        comparison[name]["first"]=table[name]["prior"]["candidates"]
        comparison[name].update({u:support[name][u] for u in ("walls","support")})
    require(not checks,"unused diagnostics")
    visits=contact.repeats(order,out)
    return dict(rows=out,comparison=comparison,sha=history.CHECKSUM,check=contact.CHECKSUM,
                repeats=visits)


def sensor(trial):
    parent=directory("optics",trial)
    p=parent/"summary.json"
    a=get(p)
    t=get(parent/"timing.json")
    require(a["hardware_matches"] and not a["hardware_errors"] and not a["accuracy_verified"]
            and a["sampled"]==a["matched"]==a["validated"]>=120
            and a["binding"]["epoch"]==99 and sha(parent/"timing.json")==a["timing"]
            and sha(parent/"numeric.json")==t["evidence"],"missing synchronized audit")
    pub=("matched","continuous","rate","c1","d1")
    q=a["sensor"]
    require(a["matched"]*12792==q["xyz_checked"],"XYZ8 audit count")
    return dict(trial=trial,sha=sha(p),**{k:a[k] for k in pub},
                points=q["xyz_points"],checked=q["xyz_checked"]),a["binding"]


def sustained(trial,binding):
    folder=directory("xyz_stream",trial)
    p=folder/"summary.json"
    u=get(p)
    start=get(folder/"begin.json")
    require(start["hardware"]==binding and start["source"]==u["source"] and not u["stored_images"]
            and u["paired"] and not u["independent_ground_truth"] and not u["accuracy_verified"]
            and sha(folder/"observations.json")==u["rows_sha"],"unknown observations")
    m=u["station"]
    s=u["summary"]
    require(m["valid_interval"] and m["totals"]["analysed"]==u["counts"]["analysed"] and
            m["expected"]==m["totals"]["received"]+m["totals"].get("missing",0) and
            s["slots"]==12792*m["totals"]["analysed"],"stream denominator")
    return dict(trial=trial,sha=sha(p),processor=m,counts=u["counts"],cloud=s,auto=u["shapes"])


def compile_page(optical,stream,power,runs):
    summary,unit=sensor(optical)
    sustained_stats=sustained(stream,unit)
    seeds=[cloud_postroute.inspect(k) for k in runs]
    require(len(set(k["design"] for k in seeds))==1 and
            len({k["run"][-2:] for k in seeds})==len(seeds),"distinct seeds")
    fired=next(r for r in seeds if r["run"]==unit["run"])
    require(fired["receipt"]==unit["receipt"] and fired["image"]==unit["bit"],"image mismatch")
    w=power_optics.parse(power)
    require(w==get(RESULTS/(power+".json")) and w["clock_rates_verified"] and not w["measured"] and
            w["project"].endswith("/"+fired["run"]),"model mismatch")
    energy={k:w[k] for k in ("total_chip_w","static_w","dynamic_w","xyz8_dynamic_w",
           "matching_dynamic_subtotal_w","estimate")}
    return dict(version="E99",source=fired["run"],sync=summary,stream=sustained_stats,seeds=seeds,
                power=energy,bench=geometry(),challenge=challenge_history.records())


def main():
    a=argparse.ArgumentParser()
    a.add_argument("optics")
    a.add_argument("stream")
    a.add_argument("power")
    a.add_argument("runs",nargs="+")
    opt=a.parse_args()
    data=compile_page(opt.optics,opt.stream,opt.power,opt.runs)
    stub=Path(__file__).with_name("acceptance_template.html")
    tmpl=stub.read_text(encoding="utf8")
    require(tmpl.count("%%RECORD%%")==1,"template")
    payload=json.dumps(data,ensure_ascii=False,separators=(",",":"),allow_nan=False).replace("<","\\u003c")
    folder=RESULTS/("review_board_"+stamp())
    folder.mkdir()
    out=folder/"index.html"
    with out.open("x",encoding="utf8") as f:f.write(tmpl.replace("%%RECORD%%",payload))
    print(out,sha(out),flush=True)


if __name__=="__main__":main()
