"""Score all CCL candidates with the same independent projected reference."""
from locator_survey import Path,SIM,OUT,sha,get,store,require,sys,pins,np
from bundle_score import truth,dist
from camera_eval import reference,location
import re

def score(name,tag):
    require(re.fullmatch(r"locator_survey_"+tag+r"_\d{8}_\d{6}_\d{6}",name),"unknown survey")
    path=SIM/(name+".json")
    data=get(path)
    require(data["sources"]==pins() and data["tag"]==tag and data["train_only"] and not data["physical"],"changed survey")
    rows=data["rows"]
    modes=sorted(set().union(*(e["modes"] for e in rows.values())))
    facts={}
    for k,z,key,m in truth(tag):
        row=dict(z=z,positive=bool(m),material=key[1],fits={})
        if m:ref,bbox=reference(m)[-2:]
        for n in modes:
            r=rows[k]["modes"].get(n,dict(found=False,reason="unsupported"))
            state=location(r,ref,bbox) if m else dict(found=r["found"])
            row["fits"][n]=dict(state,starts=r.get("labels"),saturated=r.get("reason")=="labels")
        facts[k]=row
    require(set(facts)==set(rows),"case mismatch")
    output={}
    for tag2 in ("all","near","far",500,1000,2000,3000):
        block=[a for a in facts.values() if tag2=="all" or tag2==a["z"] or
                   (tag2=="near" and a["z"]<2000) or (tag2=="far" and a["z"]>=2000)]
        if not block:continue
        result={}
        for n in modes:
            pos=[e["fits"][n] for e in block if e["positive"]]
            neg=[e["fits"][n] for e in block if not e["positive"]]
            loc=[e["surface_mm"] for e in pos if e["localized"]]
            result[n]=dict(count=len(pos),neg=len(neg),fp=sum(a["found"] for a in neg),
                saturation=sum(a["saturated"] for a in pos+neg),localized=len(loc),
                wrong=sum(a["found"] and not a["localized"] for a in pos),
                within10=sum(x<=10 for x in loc),xyz=dist(loc),starts=dist([e["starts"] for e in pos if e["starts"] is not None],(50,90,100)))
        output[str(tag2)]=result
        if tag2 in ("all","far"):
            print(tag,tag2,"eligible",len(pos),len(neg),"method matched within10 wrong_fp fp saturation p90labels")
            for k,v in result.items():print(k,v["localized"],v["within10"],v["wrong"],v["fp"],v["saturation"],v["starts"][1])
    print(store(OUT/(name+".json"),dict(sha256=sha(path),train_only=True,physical=False,scorer=sha(Path(__file__)),
                summary=output,facts=facts),True))
if __name__=="__main__":
    for t,s in zip(("matrix","vga"),sys.argv[1:]):score(s,t)
