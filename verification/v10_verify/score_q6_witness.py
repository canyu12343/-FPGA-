"""Score FPGA Q6 sample-selection strategies on synthetic stress charts only.

Report both retained coverage and error. Never promote a policy via this file.
"""
from confidence_charts_v10 import (records,truth,folder,SEEDS,STUDIES,store,OUT,
                                   stamp,np,cv2,need,sha,Path,sys,json,ROOT,H,W)
from chart_test_v10 import rates,signed_support,reliable
from geometry_v10 import q6_witness as support
import time
CLEAR=("normal","jump","gain","slanted","stair","thin")
NEG=("unrelated","flat")

def grade(k,q,selection):
    db,z=truth(k)
    err=np.abs(q.astype("f")/64.-db)
    scored=k not in NEG
    if not scored:z={"all":z["occluded"]|z["all"]}
    result={}
    for area,reg in z.items():
        if not reg.any():continue
        result[area]={m:rates(err,b,reg,scored and area!="occluded") for m,b in selection.items()}
    return result

def policies(left,right,q,c):
    want=reliable(q,c)
    old=signed_support(q,c)
    t=time.perf_counter_ns()
    bits=support.observe(left,right,q,c)
    ms=(time.perf_counter_ns()-t)/1e6
    choices=dict(trust=want,signed=old,**support.masks(bits))
    for b in choices.values():
        need(not np.any(b&~want),"invalid sample")
    return choices,ms

def tabulate(rows):
    keys=list(rows[0]["grades"]["all"])
    summary={}
    for name,sites,reg in (
         ("valid",STUDIES[:-3],"all"),("clear",CLEAR,"core"),("silhouette",CLEAR,"rim"),
         ("occluded",STUDIES[:-3],"occluded"),("negative",NEG,"all"),
         ("dark",("dark",),"all"),("white",("white",),"front"),
         ("weak",("weak",),"front"),("residual",("residual",),"all"),
         ("other",("scarce","shadows","bright"),"all")):
        results={}
        for key in keys:
            packs=[x["grades"][reg][key] for x in rows if x["case"] in sites and reg in x["grades"]]
            total=sum(y["total"] for y in packs)
            n=sum(y["n"] for y in packs)
            scored=reg!="occluded" and name!="negative"
            f=dict(n=n,total=total,coverage=round(n*100./total,5))
            if scored:
                bad=sum(y.get("bad1",0) for y in packs)
                f.update(bad=bad,err_pct=round(bad*100./total,5),
                         ok_pct=round((n-bad)*100./total,5),
                         conditional=round(bad*100./n,5) if n else None)
            results[key]=f
        summary[name]=results
    return summary

def compact(t):
    print("method     valid(ok/bad)    clear(ok/bad)     edge(ok/bad)   occ   invalid  dark(ok/bad)")
    for k in t["valid"]:
        x=lambda group:t[group][k]
        print(k.ljust(11)," ".join(f"{x(s)['ok_pct']:5.2f}/{x(s)['err_pct']:5.2f}" for s in
                 ("valid","clear","silhouette")),"%6.3f %6.4f %6.3f/%6.3f"%(
                     x("occluded")["coverage"],x("negative")["coverage"],x("dark")["ok_pct"],x("dark")["err_pct"]))

def run(n,mode):
    need(mode in ("tune","check","all"),"subset")
    seeds={"tune":SEEDS[:1],"check":SEEDS[1:],"all":SEEDS}[mode]
    d=folder(n)
    rows=[]
    for seed,k,pack in records(n,seeds):
        if k=="normal_again":continue
        sel,ms=policies(*pack)
        rows.append(dict(seed=seed,case=k,grades=grade(k,pack[2],sel),ms=ms))
    s=tabulate(rows)
    elapsed=np.percentile([z["ms"] for z in rows[1:]],[50,90,100]).tolist()
    receipt=OUT/("q6support_"+stamp()+".json")
    store(receipt,dict(cache=n,seeds=list(seeds),mode=mode,rows=rows,summary=s,
            physical=False,synthetic=True,ms_p50_p90_max=elapsed,
            source=sha(Path(__file__)),timing="single thread excluding first",version=support.version(),
            input={str(seed):sha(d/f"{seed}.json") for seed in seeds}))
    print(receipt.name,elapsed)
    compact(s)

if __name__=="__main__":run(*sys.argv[1:])
