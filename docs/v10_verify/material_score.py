"""Compare identical camera-based starts under independent and coupled texture models."""
from train_io import SIM,Path,sha,store,get,require,np
from stereo_material import pin
from policy_trial import load_bank,records
from bundle_score import truth,dimensions,dist
from shape_policy_v10 import assess
from paired_patch_v10 import FAIL
from collections import Counter
import sys

def bank_for(tag):
    path=SIM/f"material_{tag}_a.json"
    a=get(path)
    require(a["sources"]==pin(tag) and a["train_only"] and not a["physical"] and a["tag"]==tag,"changed material run")
    bank=load_bank(tag)
    require(set(a["data"])==set(bank),"incomplete")
    for k,rec in a["data"].items():
        for name,row in rec["options"].items():
            bank[k][name]["result"]["coupled"]=row
    return bank

def compare(tag):
    bank=bank_for(tag)
    context={k:(pos,cam,size) for k,cam,size,pos,old in records(tag)}
    rows=[]
    for k,z,key,m in truth(tag):
        e=dict(i=k,z=z,key=key,box=bool(m))
        rows.append(e)
        for name,record in bank[k].items():
            s,t=record["seed"],record["result"]
            if "coupled" not in t:continue
            cur=t["coupled"]
            prior=t[cur["start"]]
            r=dict(start=cur["start"])
            e[name]=r
            if "q" not in cur:
                r["reason"]=cur["reason"]
                continue
            if not cur["stats"]["converged"]:
                r["reason"]="unsettled"
                continue
            try:assess(*context[k],s,cur)
            except FAIL as exc:
                r["reason"]=str(exc)
                continue
            require(bool(m),"false geometry")
            r.update(before=dimensions(prior["q"][3:],m,z),after=dimensions(cur["q"][3:],m,z))
    summary={}
    for name in ("edges","surface"):
        results=[(r,r[name]) for r in rows if name in r]
        rejects=Counter(t["reason"] for _,t in results if "reason" in t)
        print(tag,name,len(results),rejects)
        summary[name]=dict(rejects=rejects)
        for group in ("all","textured","plain",500,1000,2000,3000):
            def use(r,v):
                if group=="all":return True
                if group=="textured":return v["start"] in ("border","joint")
                if group=="plain":return v["start"] in ("tiles","profile")
                return r["z"]==group
            selected=[v for r,v in results if "after" in v and use(r,v)]
            data=dict(n=len(selected))
            for key in ("before","after"):
                data[key]=dict(ok=sum(t[key]["good"] for t in selected),
                   max_pct=dist([t[key]["max_pct"] for t in selected]),
                   abs_pct=dist(np.abs([t[key]["err_pct"] for t in selected])))
            data["improved"]=sum(t["after"]["max_pct"]<t["before"]["max_pct"] for t in selected)
            print(" ",group,len(selected),data["before"]["ok"],data["after"]["ok"],data["improved"],
                  data["before"]["max_pct"],data["after"]["max_pct"])
            summary[name][str(group)]=data
    return dict(scorer=sha(Path(__file__)),train_only=True,physical=False,stats=summary,rows=rows,
                source=sha(SIM/f"material_{tag}_a.json"))
if __name__=="__main__":
    for tag in sys.argv[1:]:
        require(tag in ("matrix","vga"),"unsupported data")
        print(store(SIM/f"material_{tag}_scores.json",compare(tag),True))

