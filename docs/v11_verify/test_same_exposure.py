"""Re-evaluate same-frame fallback as called with an unmodified OSC9 frame, then compare sealed trials."""
from support_score import load_trials,sha,Path,get,store,require,WORK,np,argparse
from range_predict import identity,folder,restore
from burst_stream import context
from geometry_v11 import same_exposure as method,measure as m,table_native
from geometry_v10 import box_native_v10
import time,cv2


def apply(key,tag):
    require(table_native.attach() and box_native_v10.attach(),"kernels")
    root=folder(key)
    sample=get(root/"group_00/summary.json")
    *_,geom,_,_,proof=(identity if key=="Range1" else context)(sample["inputs"]["key"])
    require(proof["generated_in_memory"] and not proof["physically_captured"],"only engineering data")
    rows=[]
    for group in range(8 if key=="Range1" else 48):
        d=root/("group_%02d"%group)
        data=get(d/"summary.json")
        require(data["inputs"]==proof and len(data["frames"])==10,"experiment")
        for n,row in enumerate(data["frames"]):
            if key=="Burst1" and n!=8:continue
            f=restore(d,row,geom)
            cv2.setRNGSeed(472)
            np.random.seed(472)
            t=time.perf_counter()
            result=method.review(f,geom)
            require(result["frame"]==m.identity(f) and not result["accuracy_verified"] and
                    result["method"]=="live_model","frame identity")
            if result.get("support",{}).get("selected")=="quality":
                require(result["support"]["original"]=="no_supported_fit" and
                    result["single_frame"] and not result["inherited_dimensions"] and
                    result["depth_proof"]==table_native.witness(result["box"],m.planes(f),m.camera(geom)),
                    "unsupported claim")
            rows.append(dict(i=group*10+n,hash=row["hash"],analysis=result,
                             host_ms=(time.perf_counter()-t)*1.e3))
        if group%4==0:print(key,group,len(rows),flush=True)
    dst=WORK/("integration_"+key+"_"+tag+".json")
    dig=store(dst,dict(physical=False,source={p.name:sha(p) for p in (Path(__file__),
              Path(method.__file__),Path(method.policy.__file__))},rows=rows))
    # Compare complete poses to predictions. No dimensions are read from any label file.
    expected,pins=load_trials(key,"A",1)
    dim=0
    recovery=0
    observed=0
    for row,ref in zip(rows,expected,strict=True):
        require(row["i"]==ref["i"] and row["hash"]==ref["hash"],"mixed identity")
        result=row["analysis"]
        reference,selected=method.policy.decide(ref["views"]["native"],ref["views"].__getitem__,"rescue")
        a,b=result.get("box"),reference.get("box")
        require((a is None)==(b is None) and not result.get("error"),"availability at "+str(row["i"]))
        if a is not None:
            require(np.max(np.abs(np.asarray(a["corners"])-b["corners"]))<.0001,"pose at "+str(row["i"]))
            observed+=1
        if result.get("reason")=="dim":dim+=1
        if result.get("support",{}).get("selected")=="quality":recovery+=1
    print("PASS",key,len(rows),"box",observed,"rescued",recovery,"dim",dim,
           "time",np.percentile([r["host_ms"] for r in rows],[50,95,100]),dig)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("key",choices=("Range1","Burst1"))
    p.add_argument("tag")
    a=p.parse_args()
    require(a.tag.isalnum(),"tag")
    apply(a.key,a.tag)
