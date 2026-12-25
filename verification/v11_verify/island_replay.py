"""Replay only sealed synthetic RTL development streams, preserving failures.
Predict without labels. The separate scoring command opens labels after
checking all stream receipts, source/kernel hashes and frame identities.
"""
import crease_replay as previous
from crease_replay import (Path,sha,get,store,acquire,require,policy,versions,intake,
                  restore,m,base,optics,cv2,time,argparse,SIZE)
from geometry_v11 import island_native as island,visibility


def pins():
    parts=[Path(__file__),Path(visibility.__file__),Path(island.__file__),island.SOURCES[0],island.MODULE]
    return dict(parent=previous.pins(),added={k.name:sha(k) for k in parts})


def output(root,label,k):
    require(label.isalnum(),"tag")
    return root/("island_%s_%02d.json"%(label,k))


def compare(a,b):
    if b["reason"]=="occluded_carton":
        require(not b.get("box") and visibility.valid(b["visibility"]) and visibility.blocked(b["visibility"]),
                "unproven occlusion")
        return
    require(a.get("engine")!="native_roof" or not a.get("box") or
            {k:v for k,v in a.items() if k!="ms"}=={k:v for k,v in b.items() if k not in ("ms","visibility")},
            "replaced a verified optical measurement")
    if b.get("box"):
        require(visibility.valid(b["visibility"]) and not visibility.blocked(b["visibility"]) and
                policy.checked(b) and not b["box"]["accuracy_verified"] and
                b["lid"]["rear_cells"]>=2 and b["face_support"]>=40,"invalid result")
        if b["engine"]=="native_roof":require(optics.roof_contract.valid_record(b),"missing proof")
    if "island" in b or b.get("proposal")=="q6_island":
        require(b.get("box") and island.valid_record(b),"invalid Q6 measurement")
    else:
        require(a["reason"]==b["reason"] and a.get("box")==b.get("box"),"changed original decision")


def predict(series,label,parent):
    cv2.setNumThreads(1)
    require(base.attach() and optics.attach() and island.attach(),"build native kernels")
    root,geom,proof=acquire(series)
    frozen=pins()
    _,_,original=previous.gather(series,parent)
    for k,(digest,group) in enumerate(original):
        p=output(root,label,k)
        streams=intake(root,proof,k,series)
        if p.exists():
            old=get(p)
            require(old["pins"]==frozen and old["parent"]==digest and
                    old["streams"]==versions(streams),"input changed")
            continue
        rows=[]
        for g,i,identity,old,_ in group:
            f=restore(root/("group_%02d"%g),streams[g][0][i],geom)
            geom.identity(f)
            require(m.identity(f)==identity,"crossed exposure")
            c=f["certificate"]
            meta=dict(cam=m.camera(geom),dim=m.describe(f)["dim"],loc_ok=c["loc_ok"],loc_error=c["loc_error"])
            t=time.perf_counter()
            now=island.solve(meta,f["raw"])
            ms=1000*(time.perf_counter()-t)
            compare(old["aligned"],now)
            rows.append(dict(group=g,index=i,frame=identity,result=dict(now,ms=ms)))
        require(frozen==pins(),"changed solver")
        print("SEALED",series,k,store(p,dict(physical=False,development=True,parent=digest,
              pins=frozen,streams=versions(streams),rows=rows),True),flush=True)


def gather(series,label,parent):
    root,proof,original=previous.gather(series,parent)
    frozen=pins()
    sealed=[]
    for k,(digest,group) in enumerate(original):
        path=output(root,label,k)
        v=get(path)
        streams=intake(root,proof,k,series)
        require(v["development"] and not v["physical"] and v["pins"]==frozen and
                v["parent"]==digest and v["streams"]==versions(streams),"unsealed")
        views=[]
        for (g,i,f,a,ref),b in zip(group,v["rows"],strict=True):
            require((g,i,f)==(b["group"],b["index"],b["frame"]),"wrong frame")
            compare(a["aligned"],b["result"])
            views.append((g,i,f,dict(roof=a["aligned"],island=b["result"]),ref))
        sealed.append((sha(path),views))
    return root,proof,sealed


def score(series,label,parent):
    root,proof,sealed=gather(series,label,parent)
    from parcel_score import projected_target,inspect,check_id,table
    rows=[]
    for _,group in sealed:
        for g,i,f,methods,reference in group:
            check_id(f,reference)
            obj=projected_target(series,g,i,proof["camera"])
            item=dict(group=g,index=i,z=obj[1] if obj else 0,positive=bool(obj))
            for name,v in methods.items():
                res=inspect(v,*obj) if obj else dict(returned=bool(v.get("box")),reason=v["reason"],ms=v["ms"])
                item[name]=dict(res,alternative="island" in v)
            rows.append(item)
    report=table(rows,series)
    print("Q6 proposals",sum(r["island"]["alternative"] for r in rows))
    print("SCORED",store(root/("island_score_"+label+".json"),dict(inputs=[a for a,_ in sealed],
          physical=False,development=True,report=report,rows=rows,code=sha(Path(__file__))),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("action",choices=("predict","score"))
    p.add_argument("series",choices=SIZE)
    p.add_argument("label")
    p.add_argument("--parent",default="C")
    v=p.parse_args()
    (predict if v.action=="predict" else score)(v.series,v.label,v.parent)
