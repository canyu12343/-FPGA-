"""Paired development replay of same-exposure optical edge refinement.

The two commands are isolated. Prediction cannot import geometry labels or
read scores. Unsuccessful exposures and controls are retained verbatim.
"""
from cold_stereo_predict import (acquire,sources,require,sha,store,get,Path,SIZE,intake,
       model,policy,restore,m,np,cv2,time,argparse,versions,locked,plan)
from geometry_v11 import crease_native as optics,parcel_native as base


def pins():
    parts=[Path(__file__),Path(optics.__file__),Path(optics.roof_contract.__file__),Path(optics.profile.__file__),
           optics.MODULE,*optics.SOURCES,Path(__file__).with_name("cold_stereo_predict.py")]
    return dict(parent=locked(),added={k.name:sha(k) for k in parts})


def output(root,label,k):
    require(label.isalnum(),"tag")
    return root/("crease_%s_%02d.json"%(label,k))


def predict(series,label):
    cv2.setNumThreads(1)
    require(base.attach() and optics.attach(),"kernels")
    root,geom,proof=acquire(series)
    frozen=pins()
    for k in range(SIZE[series]):
        p=output(root,label,k)
        streams,baseline,source=sources(root,proof,series,k)
        if p.exists():
            old=get(p)
            require(old["pins"]==frozen and old["parent"]==source,"changed inputs")
            continue
        rows=[]
        for (g,i),obs in zip((a for _,cases in plan(series,k) for a in cases),baseline,strict=True):
            f=restore(root/("group_%02d"%g),streams[g][0][i],geom)
            geom.identity(f)
            require(obs["frame"]==m.identity(f) and (obs["group"],obs["index"])==(g,i),"crossed frame")
            c=f["certificate"]
            meta=dict(cam=m.camera(geom),dim=m.describe(f)["dim"],loc_ok=c["loc_ok"],loc_error=c["loc_error"])
            old=obs["values"]["boundary"]
            t=time.perf_counter()
            now=optics.camera(meta,f["raw"])
            ms=(time.perf_counter()-t)*1000
            require(now["reason"]==old["reason"] and bool(now.get("box"))==bool(old.get("box")),
                    "unexpected eligibility change")
            if now.get("box"):
                require(policy.checked(now) and now["relief"]["cells"]>=4 and now["lid"]["rear_cells"]>=2,
                        "missing witness")
                if "edges" not in now:require(now["box"]==old["box"],"changed unverified estimate")
                else:
                    ref=optics.corrected(old,meta["cam"],f["raw"])
                    require(np.allclose(ref["box"]["corners"],now["box"]["corners"],rtol=0,atol=.01),
                            "reference mismatch")
            t=time.perf_counter()
            new=optics.solve(meta,f["raw"],roof=True)
            elapsed=1000.*(time.perf_counter()-t)
            if new.get("box"):
                require(policy.checked(new) and new["lid"]["rear_cells"]>=2,"new depth proof")
                if new["engine"]=="native_roof":
                    require(optics.roof_contract.valid_record(new),"invalid roof")
                    require(old.get("box") or new["roof_mode"]=="recovered","unjustified addition")
            rows.append(dict(group=g,index=i,frame=obs["frame"],result=dict(now,ms=ms),
                             aligned=dict(new,ms=elapsed)))
        require(frozen==pins(),"changed solver")
        print("SEALED",series,k,store(p,dict(physical=False,development=True,parent=source,
             pins=frozen,streams=versions(streams),rows=rows),True),flush=True)


def gather(series,label):
    root,geom,proof=acquire(series)
    digest=pins()
    ledgers=[]
    for k in range(SIZE[series]):
        path=output(root,label,k)
        p=get(path)
        streams,baseline,source=sources(root,proof,series,k)
        require(p["development"] and not p["physical"] and p["pins"]==digest and p["parent"]==source
             and p["streams"]==versions(streams),"input changed")
        views=[]
        for (g,i),a,b in zip((v for _,cases in plan(series,k) for v in cases),baseline,p["rows"],strict=True):
            require(a["frame"]==b["frame"] and (b["group"],b["index"])==(g,i),"wrong exposure")
            old,ref=a["values"]["route"],a["values"]["boundary"]
            val=b["result"]
            require(val["reason"]==ref["reason"] and bool(val.get("box"))==bool(ref.get("box")),
                    "changed eligibility")
            if val.get("box"):
                require(policy.checked(val) and not val["box"]["accuracy_verified"] and
                    val["lid"]["rear_cells"]>=2 and val["face_support"]>=40,"invalid profile")
            roof=b["aligned"]
            if roof.get("box"):
                require(policy.checked(roof) and not roof["box"]["accuracy_verified"] and
                    roof["lid"]["rear_cells"]>=2 and roof["face_support"]>=40,"invalid full fit")
                if roof["engine"]=="native_roof":require(optics.roof_contract.valid_record(roof),"invalid projection")
            views.append((g,i,b["frame"],dict(original=ref,refined=val,route=old,aligned=roof,
                   combined=val if val.get("box") else old),streams[g][0][i]))
        ledgers.append((sha(path),views))
    return root,proof,ledgers


def score(series,label):
    root,proof,sealed=gather(series,label)
    from parcel_score import projected_target,inspect,check_id,table
    rows=[]
    for _,group in sealed:
        for g,i,f,methods,reference in group:
            check_id(f,reference)
            obj=projected_target(series,g,i,proof["camera"])
            item=dict(group=g,index=i,z=obj[1] if obj else 0,positive=bool(obj))
            for name,v in methods.items():
                res=inspect(v,*obj) if obj else dict(returned=bool(v.get("box")),
                          reason=v.get("reason"),ms=v["ms"])
                item[name]=dict(res,refined="edges" in v,issue=v.get("profile_reason"))
            rows.append(item)
    report=table(rows,series)
    print("SCORED",store(root/("crease_score_"+label+".json"),dict(inputs=[a for a,_ in sealed],
          physical=False,development=True,report=report,rows=rows,code=sha(Path(__file__))),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("action",choices=("predict","score"))
    p.add_argument("series",choices=SIZE)
    p.add_argument("label")
    v=p.parse_args()
    (predict if v.action=="predict" else score)(v.series,v.label)
