"""Pure inference. One pair at a time, unchanged primary seeds and control fits."""
import sys,json
from time import perf_counter
from train_io import Path,ROOT,SIM,catalog,image,require,sha,store,get
from policy_trial import load_bank,records,frozen
from paired_modes import pairs
from paired_patch_v10 import solve,FAIL
from face_bundle_v10 import evidence
from contest_record_v9 import dump

def inputs(tag):
    if tag=="matrix":
        for k,identity,arrays,cam in pairs():yield k,identity,arrays,cam
    elif tag=="vga":
        for k,f in catalog()[0].items():yield k,f["raw"],image(f["raw"]),f["cal"]
    else:raise ValueError("unknown source")

def pin(tag):
    return {**frozen(tag),**{p.name:sha(p) for p in [Path(__file__),ROOT/"software/host_pc/paired_patch_v10.py"]}}

def material(lr,q,c,s,t):
    start=next(k for k in ("border","joint","tiles","profile","entry") if "q" in t.get(k,{}))
    b=t[start]
    try:
        p,stats=solve(lr,s,b["q"],b["stats"].get("blur",1.))
        out=dict(start=start,q=p.tolist(),stats=stats)
    except FAIL as exc:return dict(start=start,reason=str(exc) or type(exc).__name__)
    try:out["proof"]=evidence(lr,q,c,s,p)
    except FAIL as exc:out["rejection"]=str(exc)
    return out

def run(tag):
    frozen=pin(tag)
    bank=load_bank(tag)
    positions={k:(pos,old) for k,_,_,pos,old in records(tag)}
    data={}
    begin=perf_counter()
    for k,identity,arrays,cam in inputs(tag):
        pos,old=positions[k]
        trial={}
        if pos["found"] and old["state"]!="v9_retained":
            for method,item in bank[k].items():
                p=material(arrays[:2],*arrays[2:],item["seed"],item["result"])
                trial[method]=json.loads(dump(p))
        data[k]=dict(raw=identity,options=trial)
        if len(data)%10==0:print(tag,len(data),round(perf_counter()-begin,2),flush=True)
    require(set(data)==set(bank)==set(positions) and pin(tag)==frozen,"incomplete inference")
    return dict(tag=tag,sources=frozen,data=data,train_only=True,physical=False)
if __name__=="__main__":
    for tag in sys.argv[1:]:
        require(tag in ("vga","matrix"),"no such trial")
        print(store(SIM/f"material_{tag}_a.json",run(tag),True))

