"""Run a new geometry initialiser against the *same* sealed desk proposals."""
from desk_ledger_v10 import (cases,RIG,BLANK,ROOT,OUT,Path,get,sha,store,stamp,sys,
               time,collections,require,FAIL,cv2,np)
from run_empty_v10 import inputs
from geometry_v10.desk_pose import proposals
from geometry_v10.empty_fit import solve,observations,unpack

PROPOSALS={
    "tripod":("empty_seed_20261221_202832_904935","44b156d05d0ad6b74add767488c7cd8d08a7f4bbb14565d57e30ed16c622958d"),
    "drift":("desk_trial_20261221_203831_663209","d2086107288a2dce6fd1f4d9f0ba221abe8409c250791995548746149fbdf8ca")}

def poses(source):
    n,h=PROPOSALS[source]
    p=OUT/(n+".json")
    require(sha(p)==h,"changed proposals")
    rec=get(p)
    require(rec["train_only"] and not rec["physical"] and rec["rig"]==RIG and len(rec["rows"])==80,
            "only development cameras")
    bg=rec["background"] if source=="tripod" else rec["empty"]
    for j,key,arr,cam,blank,s in cases(bg):
        row=rec["rows"][j-1]
        require(row["source"]==s and j==row["seq"],"bad sequence")
        if not row["ok"]:
            yield j,key,arr,cam,None,None,s,bg
            continue
        start=row["seed"] if "seed" in row else row["model"]["start"]
        registered=[]
        for I,q in zip(blank,start["reference"]):
            M=np.array([[1.,0.,q["dx"]],[0.,1.,q["dy"]]],"f")
            t=cv2.warpAffine(I,M,I.shape[::-1],flags=cv2.INTER_CUBIC|cv2.WARP_INVERSE_MAP,
                             borderMode=cv2.BORDER_REFLECT101)
            registered.append(t*np.float32(q["gain"])+np.float32(q["bias"]))
        yield j,key,arr,cam,start,tuple(registered),s,bg

def code():
    return dict(inputs(),**{p.name:sha(p) for p in (Path(__file__),ROOT/"software/host_pc/geometry_v10/desk_pose.py")})

def envelope(arr,rec,back):
    require(rec is not None,"no_seed")
    best,d=proposals(arr[:2],arr[2],arr[3],rec,back)
    p=best[0][1]
    sc=unpack(rec["table"])
    try:
        obs,bad=observations(arr[:2],arr[2],arr[3],sc,p,rec["sigma"],rec["desk"])
    except FAIL as exc:obs,bad=[],str(exc)
    info=dict(start=dict(rec,start=p.tolist(),before=rec["start"]),candidates=[q.tolist() for loss,q in best],
          criterion=d,obs=obs,missing=bad,field_verified=False)
    try:
        fit,stats=solve(arr[:2],back,rec,p,obs,1)
        info.update(fit=fit.tolist(),stats=stats)
    except FAIL as exc:info["reason"]=str(exc)
    return info

def run(source):
    table=code()
    rows=[]
    start=time.perf_counter()
    for j,k,arr,cam,rec,blank,h,bg in poses(source):
        t=time.perf_counter()
        try:
            model=envelope(arr,rec,blank)
            row=dict(model=model,ok="fit" in model)
            if not row["ok"]:row["reason"]=model["reason"]
        except FAIL as e:row=dict(ok=False,reason=str(e) or type(e).__name__)
        rows.append(dict(row,seq=j,source=h,key=k,ms=(time.perf_counter()-t)*1000.))
        if j%10==0:print(j,collections.Counter(x.get("reason","fit") for x in rows),
                        round(time.perf_counter()-start,2),flush=True)
    require(len(rows)==80 and table==code(),"changed solver inputs")
    path=OUT/("desk_envelope_"+stamp()+".json")
    data=dict(train_only=True,physical=False,rig=RIG,reference=BLANK[bg],
              empty=bg,source=PROPOSALS[source],mode="envelope",rows=rows,code=table)
    print(path.stem,store(path,data),flush=True)

if __name__=="__main__":run(sys.argv[1])

