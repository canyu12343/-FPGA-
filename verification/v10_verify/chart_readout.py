"""Verify all chart ablations, including negative controls. No network or device."""
import chart_test_v10 as ref
import chart_rectify_v10 as warp
from geometry_v10 import vertical_fit as optical
from chart_test_v10 import OUT,verify,ROOT,sys,sha,Path,json,need,SITES,stamp,store
from statistics import mean
import re

def table(run):
    d,p=verify(run)
    b=sha(p)
    evidence={}
    groups={}
    for seed in (41,42,43):
        for kind in ("raw","blur","vertical"):
            matches=[]
            for f in OUT.glob("chart_"+str(seed)+"_"+kind+"_*.json"):
                v=json.loads(f.read_bytes())
                if v["simulator"]==run:matches.append((v,f))
            need(len(matches)==1,"missing or ambiguous experiment")
            v,f=matches[0]
            evidence[f.name]=sha(f)
            need(v["manifest"]==sha(d/"manifest.json") and v["binary"]==b and v["parameters"]==SITES
                 and v["seed"]==seed and v["blur"]==(kind=="blur") and v["synthetic"] and not v["desk"]
                 and v["driver"]==sha(Path((warp if kind=="vertical" else ref).__file__))
                 and v["coverage_source"]==sha(ROOT/"software/host_pc/geometry_v10/stream_dashboard.py")
                 and v["confidence"]==sha(ROOT/"software/host_pc/udp_contest_v9.py"),"unverified test")
            data=v["cases"]
            need(set(data)==set(SITES) and data["repeat"]==data["clean"],"population or history")
            if kind=="vertical":
                need(re.fullmatch(r"row_model_\d+_\d{8}_\d{6}_\d{6}\.json",v["prediction"]),"path")
                pred=OUT/v["prediction"]
                frozen=json.loads(pred.read_bytes())
                evidence[pred.name]=sha(pred)
                need(evidence[pred.name]==v["prediction_hash"] and frozen["fit_seed"]==seed+50 and
                     frozen["score_seed"]==seed and frozen["optical"]==sha(Path(optical.__file__)) and
                     frozen["fixture"]==sha(Path(ref.__file__)) and frozen["driver"]==v["driver"],
                     "unknown fit")
                for k,result in frozen["fits"].items():
                    if not result["fit_allowed"]:
                        need(data[k]==groups[seed,"raw"][k],"undisclosed correction")
                    else:need(k not in ("unrelated","flat","clean","repeat"),"false profile")
            groups[seed,kind]=data
    score={}
    for case in SITES:
        if case=="repeat":continue
        neg=case in ("flat","unrelated")
        score[case]=dict(negative=neg)
        for kind in ("raw","blur","vertical"):
            rows=[groups[i,kind][case] for i in (41,42,43)]
            stats=[r["stats"]["overlay" if neg else "reliable"]["interior"] for r in rows]
            need(all(s["total"]==208658 and 0<=s["n"]<=s["total"] for s in stats),"ROI")
            scores=[100.*(a["n"]-(0 if neg else a["bad1"]))/a["total"] for a in stats]
            score[case][kind]=dict(mean_pct=mean(scores),min_pct=min(scores),max_pct=max(scores),
                                  ccl_errors=sum(int(bool(r["flags"])) for r in rows))
        print(case,*(round(score[case][kind]["mean_pct"],3) for kind in ("raw","blur","vertical")))
    return dict(sim=run,hardware=False,frames=9*len(SITES),seeds=[41,42,43],
                files=evidence,score=score,auditor=sha(Path(__file__)))

if __name__=="__main__":
    result=table(sys.argv[1])
    if sys.argv[2:]==["--save"]:
        d=OUT/("chart_result_"+stamp()+".json")
        print(d.name,store(d,result))
