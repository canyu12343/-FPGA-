"""Seal predictions before joining CAD annotations. No truth loaded here."""
from desk_ledger_v10 import (cases,RIG,BLANK,ROOT,OUT,Path,sha,store,stamp,
                            sys,time,collections,require,FAIL)
from geometry_v10.empty_fit import estimate
import hashlib,json

def inputs():
    result={}
    for base,names in (("verification/v10_verify",("run_empty_v10","desk_ledger_v10","train_io","rtl_replay_check")),
        ("software/host_pc/geometry_v10",("empty_fit","empty_support")),
        ("software/host_pc",("mixed_panel_v9","visible_faces_v9","rigid_stereo_fit_v9","silhouette_seed_v10",
        "rigid_kernels_v9","desk_registration_v9","tangent_cuboid_v9","panel_pose_v9"))):
        for name in names:
            k=base+"/"+name+".py"
            result[k]=sha(ROOT/k)
    return result

def run(n,mode):
    require(mode in ("full","constant","silhouette","wrong"),"unknown fit")
    table=inputs()
    rows=[]
    start=time.perf_counter()
    for j,k,(l,r,q,c),cam,blank,h in cases(n,mode=="wrong"):
        t=time.perf_counter()
        try:row=dict(ok=True,model=estimate((l,r),q,c,cam,blank,int(mode!="constant"),mode!="silhouette"))
        except FAIL as e:row=dict(ok=False,reason=str(e) or type(e).__name__)
        rows.append(dict(row,seq=j,source=h,key=k,ms=(time.perf_counter()-t)*1000.))
        if j%10==0:print(j,collections.Counter(x.get("reason","fit") for x in rows),
                         round(time.perf_counter()-start,2),flush=True)
    require(len(rows)==80 and table==inputs(),"changed solver inputs")
    t=stamp()
    path=OUT/("desk_trial_"+t+".json")
    data=dict(train_only=True,physical=False,rig=RIG,reference=BLANK[n],
              empty=n,mode=mode,rows=rows,code=table)
    checksum=store(path,data)
    print(path.stem,checksum,flush=True)

if __name__=="__main__":run(*sys.argv[1:])

