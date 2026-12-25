"""Support ablation on TRAIN. Same pixels and pose seed in both paths."""
from phase_trial import deps
from train_io import ROOT,SIM,sha,Path,get,require,store,INPUT_SHA,catalog,image,np
from radiance_trial import proposals
from desk_band_v10 import align,FAIL
from cuboid_review_v10 import spans,fit
from time import perf_counter
import sys

def code():
    return {**deps(),"band":sha(ROOT/"software/host_pc/desk_band_v10.py"),"band_trial":sha(Path(__file__)),
            "phase":sha(SIM/"phase_a.json")}
def predict(mode):
    start=perf_counter()
    stop=code()
    inputs,_=catalog()
    a=get(SIM/"phase_a.json")
    m=get(SIM/"cuboid_a.json")
    require(a["sources"]==deps(),"wrong scenes")
    rows={}
    for k,options in proposals():
        current=a["data"][k]
        entry={}
        rows[k]=entry
        if not current:continue
        name=current["which"]
        item=options[name]
        l,r,q,c=image(inputs[k]["raw"])
        try:
            s=align((l,r),q,c,item,blur=.90 if mode=="band" else 0.)
            entry.update(which=name,desk=s["desk"],table=s["table"],transport=s["start"])
            if m["data"][k].get("candidate",{}).get("model")=="profile":
                t,d=fit((l,r),s)
                entry.update(q=t.tolist(),stats=d)
        except FAIL as e:entry["reason"]=str(e) or type(e).__name__
        if len(rows)%25==0:print(len(rows),round(perf_counter()-start,1),flush=True)
    require(stop==code() and set(rows)==set(inputs),"modified inputs")
    return dict(inputs=INPUT_SHA,sources=stop,data=rows,train_only=True,physical=False,mode=mode)

if __name__=="__main__":
    for mode in sys.argv[1:]:
        require(mode in ("band","raw"),"wrong pass")
        path=SIM/("optical_"+mode+"_a.json")
        print(store(path,predict(mode),True))
