"""Compare the sealed analytical and native solvers using the same exposures."""
import numpy as np
from line_replay import (get,store,sha,require,acquire,SIZE,path,stamp,pins,Path,argparse)
from cold_replay import target


def summary(method,records):
    pos=[x[method] for x in records if x["positive"] and x[method].get("returned")]
    neg=[x[method] for x in records if not x["positive"] and x[method].get("returned")]
    def counts(rows):
        accepted=[x for x in rows if x[method].get("returned")]
        joint=sum(x[method]["joint"] for x in accepted)
        all5=sum(x[method]["joint"] and x[method]["volume_ok"] for x in accepted)
        return [len(rows),len(accepted),joint,all5]
    values={z:counts([x for x in records if x["z"]==z]) for z in (500,1000,2000,3000)}
    values["all"]=counts([x for x in records if x["positive"]])
    values["false"]=len(neg)
    if pos:
        values["error"]=np.percentile([x["max_pct"] for x in pos],[50,90,100]).round(4).tolist()
        values["solve_ms"]=np.percentile([x["ms"] for x in pos],[50,95,100]).round(4).tolist()
    return values


def compare(analytical,native):
    baseline=[];fast=[];size=[];xyz=[]
    for series in SIZE:
        root,_,_=acquire(series)
        a=target(root,analytical)
        b=path(root,native)
        prev=get(a)
        now=get(b)
        require(prev["code"]==pins() and now["code"]==stamp() and prev["registered"] and
                prev["inputs"]==now["inputs"] and all(x["development"] and not x["physical"]
                for x in (prev,now)),"changed code or replay")
        table0=get(root/("envelope_score_"+analytical+".json"))
        table1=get(root/("line_score_"+native+".json"))
        require(table0["inputs"]==sha(a) and table0["scorer"]==pins()["cold_replay.py"] and
                table1["inputs"]==sha(b),"different predictions")
        for x,y,t,v in zip(prev["rows"],now["rows"],table0["rows"],table1["rows"],strict=True):
            require(x["frame"]==y["frame"] and t["z"]==v["z"] and
                len({(r["group"],r["index"]) for r in (x,y,t,v)})==1,"identity")
            old=x["values"]["lines"]
            new=y["line"]
            require(old["reason"]==new["reason"] and
                    old.get("decision")==new.get("decision") and
                    bool(old.get("box"))==bool(new.get("box")),"changed acceptance")
            if old.get("box"):
                size.append(np.max(abs(np.array(old["box"]["dims"])-new["box"]["dims"])))
                xyz.append(np.max(abs(np.array(old["box"]["corners"])-new["box"]["corners"])))
            baseline.append(t)
            fast.append(v)
    require(len(fast)==252 and size and max(size)<.01 and max(xyz)<.01,"line regression")
    for method in ("seed","contours","profiles","both","areas","lines","line"):
        data=summary(method,fast if method=="line" else baseline)
        print(method,data)
    print("max abs deviation mm",max(size),max(xyz))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("analytical")
    parser.add_argument("native")
    a=parser.parse_args()
    compare(a.analytical,a.native)
