"""Replay sealed input proposals. Keys never cross into the geometry function."""
from desk_envelope_v10 import poses,PROPOSALS,code
from desk_ledger_v10 import OUT,ROOT,RIG,BLANK,Path,get,store,require,sha,stamp,np,FAIL,time,collections,sys
BASE=("desk_envelope_20261221_204011_704060","a61e9049f5b313a2d300f402b90ac6dd5fd16e1355fefe74386577dbb3ef5c32")

def prepared(which=BASE):
    p=OUT/(which[0]+".json")
    require(sha(p)==which[1],"changed envelope")
    v=get(p)
    require(v["mode"]=="envelope" and v["code"]==code(),"unverified solver")
    source=next(k for k,t in PROPOSALS.items() if list(t)==v["source"])
    for j,k,arr,cam,rec,blank,h,bg in poses(source):
        row=v["rows"][j-1]
        require(row["source"]==h and row["key"]==k and row["seq"]==j,"sequence mismatch")
        # Keep the pre-optimization data only. No prior decisions or scores.
        m=row.get("model",{})
        seed={k:m[k] for k in ("start","candidates","criterion","obs","missing") if k in m}
        yield j,k,arr,cam,rec,blank,h,bg,seed

def execute(tag,mode,solver,dependencies,which=BASE):
    def pin():return dict(code(),**{p.name:sha(p) for p in (Path(__file__),*dependencies)})
    table=pin()
    rows=[]
    start=time.perf_counter()
    for j,k,arr,cam,rec,blank,h,bg,seed in prepared(which):
        t=time.perf_counter()
        try:
            require(seed,"empty_proposal")
            fit,stats=solver(arr,rec,blank,seed)
            row=dict(ok=True,model=dict(seed,fit=fit.tolist(),stats=stats,field_verified=False))
        except FAIL as e:row=dict(ok=False,reason=str(e) or type(e).__name__)
        rows.append(dict(row,seq=j,source=h,key=k,ms=(time.perf_counter()-t)*1000.))
        if j%10==0:print(j,collections.Counter(x.get("reason","fit") for x in rows),
                        round(time.perf_counter()-start,2),flush=True)
    require(len(rows)==80 and pin()==table,"changed solver")
    path=OUT/("desk_"+tag+"_"+stamp()+".json")
    data=dict(train_only=True,physical=False,rig=RIG,reference=BLANK[bg],
              empty=bg,source=which,mode=mode,rows=rows,code=table)
    print(path.stem,store(path,data),flush=True)

