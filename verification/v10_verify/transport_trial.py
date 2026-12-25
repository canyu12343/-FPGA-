"""TRAIN-only control. Vary the table, keeping the seed, images and image losses fixed."""
from phase_trial import deps
from train_io import ROOT,SIM,sha,Path,get,require,store,INPUT_SHA,catalog,image,np
from radiance_trial import proposals
from support_phase_v10 import project_seed,unpack,FAIL
from cuboid_review_v10 import spans,fit
from score import dimensions,refs,dist
from time import perf_counter
import sys

def stamp():
    return {**deps(),"transport_trial":sha(Path(__file__)),"phase_a":sha(SIM/"phase_a.json")}
def predict():
    start=perf_counter()
    stop=stamp()
    inputs,_=catalog()
    a=get(SIM/"phase_a.json")
    m=get(SIM/"cuboid_a.json")
    require(a["sources"]==deps(),"stale support")
    rows={}
    for k,options in proposals():
        candidates={}
        row=m["data"][k]
        rows[k]=candidates
        if "candidate" not in row:continue
        orig=row["candidate"]
        current=a["data"][k]
        name=current["which"]
        require(name==orig["source"],"different seed")
        obs=options[name]
        v=current["variants"]
        pair=image(inputs[k]["raw"])[:2]
        for test in ("initial","dense","q6_balanced"):
            if "table" not in v[test]:continue
            t=unpack(v[test]["table"])
            stats=v[test].get("info",{})
            if "shift_y_px" not in stats:stats=dict(stats,shift_y_px=obs["desk"]["shift_y_px"])
            try:
                temp=project_seed(obs,t,stats)
                if orig["model"]=="profile":pose,metrics=fit(pair,temp,background=True)
                else:pose,metrics=np.array(temp["start"]),{}
                candidates[test]=dict(q=pose.tolist(),dims=spans(pose).tolist(),stats=metrics)
            except FAIL as e:candidates[test]=dict(reason=str(e) or type(e).__name__)
        if len(rows)%25==0:print(len(rows),round(perf_counter()-start,1),flush=True)
    require(stop==stamp() and set(rows)==set(inputs),"missing inputs")
    return dict(inputs=INPUT_SHA,sources=stop,data=rows,train_only=True,physical=False)

def evaluate(file):
    a=get(file)
    require(a["sources"]==stamp() and a["inputs"]==INPUT_SHA,"code changed")
    m=get(SIM/"cuboid_a.json")
    rows=[]
    for k,z,key,obj in refs():
        if not obj:continue
        base=m["data"][k].get("candidate")
        if not base:continue
        scores=dict(current=dimensions(base["spans_mm"],obj[0],z))
        for name,v in a["data"][k].items():
            if "dims" in v:scores[name]=dimensions(v["dims"],obj[0],z)
        rows.append(dict(i=k,z=z,key=key,model=base["model"],scores=scores))
    result={}
    for model in ("profile","desk"):
        for name in ("initial","dense","q6_balanced"):
            for zz in (0,500,1000,2000,3000):
                group=[r["scores"] for r in rows if (not zz or r["z"]==zz) and name in r["scores"] and r["model"]==model]
                token=f"{model}_{name}_{zz}"
                t={k:dict(n=len(group),ok=sum(v[k]["good"] for v in group),error=dist([v[k]["max_pct"] for v in group])) for k in ("current",name)}
                result[token]=t
                print(token,*t.values())
    return dict(rows=rows,summary=result,index=sha(file),train_only=True,physical=False)
if __name__=="__main__":
    path=SIM/"transport_a.json"
    if "--score" not in sys.argv:print(store(path,predict(),True))
    print(store(SIM/"transport_a_scores.json",evaluate(path),True))
