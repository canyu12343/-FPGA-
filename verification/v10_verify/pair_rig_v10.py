"""Two TRAIN exposures of the same parcel, new position and pose, same optics.

Association comes from the generation ledger. No size or scene annotations
are loaded and the solver cannot read any names or sequence numbers.
"""
from rig_replay_v10 import ROOT,OUT,require,FAIL,get,store,sha,Path,stamp,time,sys,prepared
from geometry_v10 import desk_pair,opaque_desk,desk_lines
SINGLE=("desk_profile_20261221_205529_563451","afc1253ac624e9ccd509b77d6b0768508dfbd4fc5dd11170278addface21afe3")
DRIFT=("desk_profile_20261221_210458_916712","6cc38bc3bf7d8d79c32363d65a3fb6a4d34e431098121da148c51cb090c661fc")

def measurements(source):
    path=OUT/(source[0]+".json")
    require(sha(path)==source[1],"reference changed")
    a=get(path)
    require(a["mode"]=="smooth" and a["train_only"] and not a["physical"] and len(a["rows"])==80,"profile")
    for j,k,arr,cam,rec,blank,h,bg,seed in prepared(a["source"]):
        prior=a["rows"][j-1]
        require(k==prior["key"] and h==prior["source"] and j==prior["seq"],"inputs")
        yield k,(arr,rec,blank,prior.get("model"))

def deps():
    return {k.name:sha(k) for k in (Path(__file__),Path(desk_pair.__file__),Path(opaque_desk.__file__),
                 Path(desk_lines.__file__),Path(__file__).with_name("rig_replay_v10.py"))}

def run(mode,source):
    start=time.perf_counter()
    d=deps()
    it=iter(measurements(source))
    rows=[]
    for k,v in it:
        t,u=next(it)
        i=int(k[-7:-4])
        require(i%2==0 and t==k[:-7]+f"{i+1:03d}.npz","association")
        tick=time.perf_counter()
        try:
            require(v[-1] and u[-1],"missing_view")
            a=desk_pair.combine((v,u),mode)
            row=dict(ok=True,fit=a)
        except FAIL as e:row=dict(ok=False,reason=str(e))
        rows.append(dict(row,keys=[k,t],ms=(time.perf_counter()-tick)*1.e3))
        if len(rows)%5==0:print(len(rows),sum(r["ok"] for r in rows),round(time.perf_counter()-start,2),flush=True)
    require(d==deps() and len(rows)==40,"sources")
    p=OUT/("duo_rig_"+stamp()+".json")
    print(p.stem,store(p,dict(train_only=True,physical=False,mode=mode,single=source,rows=rows,code=d)))
if __name__=="__main__":run(sys.argv[1],{"tripod":SINGLE,"drift":DRIFT}[sys.argv[2]])

