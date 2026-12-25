"""Bind the resampling decision to the saved, pre-score geometry."""
from train_io import ROOT,Path,SIM,require,sha,get,store
from shape_policy_v10 import decide
from position_refit_v10 import update
from policy_trial import records,load_bank,frozen
from contest_record_v9 import dump
import json,sys

def pin(tag):
    return dict(frozen(tag),refit=sha(ROOT/"software/host_pc/position_refit_v10.py"),
                experiment=sha(Path(__file__)),prior=sha(SIM/f"policy_{tag}_a.json"))

def decisions(tag):
    bank=load_bank(tag)
    policy=get(SIM/f"policy_{tag}_a.json")
    require(policy["sources"]==frozen(tag),"unbound decision")
    for k,cam,size,old,early in records(tag):
        d=policy["data"][k]
        rec=dict(options={})
        p,rec=update(old,rec,d,bank[k])
        require(p["found"]==old["found"],"detection decision changed")
        yield k,cam,old,p,d,rec

def run(tag):
    start=pin(tag)
    rows={k:json.loads(dump(p)) for k,cam,old,p,d,rec in decisions(tag)}
    require(pin(tag)==start and len(rows)==(160 if tag=="matrix" else 572),"changed run")
    return dict(sources=start,tag=tag,train_only=True,physical=False,data=rows)

def score(tag,path):
    from camera_eval import reference,location
    from bundle_score import truth
    from location_score import summary
    from collections import Counter
    a=get(path)
    require(a["sources"]==pin(tag) and a["train_only"] and not a["physical"],"invalid predictions")
    orig={k:old for k,cam,size,old,s in records(tag)}
    out=[]
    for k,z,key,m in truth(tag):
        e=a["data"][k]
        ref,box=reference(m)[-2:] if m else (None,None)
        def error(t):
            if not m:return dict(found=t["found"])
            return location(dict(found=t["found"],reason="rejected",**t.get("position",{})),ref,box)
        out.append(dict(i=k,z=z,key=key,positive=bool(m),now=error(e),previous=error(orig[k]),route=e["route"],
                   status=e.get("refit",{}).get("reason","refined" if "refit" in e else "original")))
    stats={"all":summary(out)}
    for z in (500,1000,2000,3000):stats[str(z)]=summary([e for e in out if e["z"]==z])
    if tag=="matrix":stats["720p"]=summary([e for e in out if e["z"]>=2000])
    for g in set(e["key"][0] for e in out):stats[g]=summary([e for e in out if e["key"][0]==g])
    counts=dict(Counter(e["status"] for e in out))
    print(tag,counts,stats["all"])
    for label,entry in stats.items():
        print(label,*[(entry[t]["within10"],entry[t]["xyz_mm"]) for t in ("previous","now")])
    return dict(train_only=True,physical=False,scores=stats,counts=counts,tag=tag,prediction=sha(path),rows=out)
if __name__=="__main__":
    for tag in sys.argv[1:]:
        require(tag in ("matrix","vga"),"unsupported population")
        path=SIM/f"refit_{tag}_a.json"
        print(store(path,run(tag),True))
        print(store(SIM/f"refit_{tag}_scores.json",score(tag,path),True))

