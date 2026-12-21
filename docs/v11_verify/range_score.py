"""Join physical dimensions of analytic scenes only after prediction files are sealed."""
from dev_pixels import sha,require,store,get,np,cv2,Path
from range_stream import N,DIST,folder,recipe,generated,fixture,wire
from range_predict import deps
from admission_score import iou
from collections import Counter
import argparse

TARGET=dict(zip(DIST,(1.,1.5,2.,3.)))

def masks(camera,truth,view):
    C,size,M,down,h,empty=truth
    if empty:return {}
    corners=C+(np.array([[i,j,k] for i in (-1,1) for j in (-1,1) for k in (-1,1)])*size*.5)@M.T
    f,g,x,y,B,dc=[camera[k] for k in ("fx","fy","cx","cy","baseline_mm","d_cx")]
    uv=corners[:,:2]/corners[:,2:]*[f,g]+[x,y]
    bound=np.r_[uv.min(0),uv.max(0)]
    rig=np.array([B/2.,0.,0.])
    yy,xx=np.mgrid[0:480,0:640]
    rays=np.stack(((xx-x)/f,(yy-y)/g,np.ones_like(xx)),axis=-1)
    local=rays@M
    inv=np.where(abs(local)<1.e-10,1.e-10,local)
    near=(C@M-size*.5)/inv
    far=(C@M+size*.5)/inv
    entry=np.minimum(near,far).max(axis=-1)
    in_box=(entry>0)&(entry<=np.maximum(near,far).min(axis=-1))
    interior=cv2.erode(in_box.astype("u1"),np.ones((13,13),"u1")).astype(bool)
    edge=in_box&~interior
    q,c=view["disp_q"],view["conf"]
    reliable=wire.reliable(q,c)
    def region(v):
        mask=v&reliable
        e=q[mask]/64.-dc-f*B/entry[mask]
        return dict(pixels=int(v.sum()),trusted=int(mask.sum()),
                    mae_px=float(np.mean(abs(e))) if e.size else None,
                    bad_1px=int(np.count_nonzero(abs(e)>1.)))
    return dict(roi=bound.tolist(),center=C.tolist(),size=size.tolist(),
                center_range=float(np.linalg.norm(C-rig)),inner=region(interior),edge=region(edge))

def inspect(r,gt,z):
    b=r.get("box") or r
    info=dict(ms=r.get("ms"),reason=r.get("reason") or (r.get("surface") or {}).get("reason"))
    if r.get("surface",{}).get("found"):
        info.update(located=iou(r["surface"]["roi"],gt["roi"])>=.5 if gt else False,location_return=True)
    if "dims" not in b:return info
    if not gt:return dict(info,returned=True)
    units=np.asarray(b["dims"])
    size=np.asarray(gt["size"])
    error=100.*(units/size-1.)
    limit=TARGET[z]
    volume=100.*float(units.prod()/size.prod()-1.)
    chi=float(max(abs(error)))
    info.update(returned=True,good=chi<limit,volume_ok=abs(volume)<limit,volume=volume,
                signed=error.tolist(),max_pct=chi)
    if "xyz" in b:
        distance=100.*float(b["rig_range_mm"]/gt["center_range"]-1.)
        delta=float(np.linalg.norm(np.asarray(b["xyz"])-gt["center"]))
        info.update(center_error_mm=delta,range_pct=distance,joint=bool(abs(distance)<limit and chi<limit))
    return info

def read(root,groups,label):
    records=[]
    pin=deps()
    for k in groups:
        group=root/("group_%02d"%k)
        path=group/("predictions_"+label+".json")
        a=get(path)
        require(a["synthetic"] and a["index"]==k and a["code"]==pin and
                a["provenance"]==sha(group/"summary.json"),"unverified prediction")
        meta=get(group/"summary.json")
        cam=meta["inputs"]["camera"]
        for j,((tag,mode,args),r,ref) in enumerate(zip(recipe(k),a["results"],meta["frames"],strict=True)):
            require(r["source"]==ref["hash"]==sha(group/ref["pixels"]) and
                    j==r["i"] and ref["expected_index"]==k*N+j,"incorrect source")
            with generated(tag,args) as name:truth=fixture.parameters(None,name)
            view=np.frombuffer((group/ref["pixels"]).read_bytes(),wire.DTYPE).reshape(480,640)
            gt=masks(cam,truth,view)
            positive=mode in (1,2)
            z=args[3]
            item=dict(group=k,row=j,style=tag,mode=mode,positive=positive,distance=z,pin=sha(path))
            hw=r["proposal"]
            item["hw"]=bool(hw)
            item["match"]=bool(positive and hw and iou([hw[s] for s in ("x0","y0","x1","y1")],gt["roi"])>=.50)
            item["results"]={k:inspect(v,gt if positive else {},z) for k,v in r["estimates"].items()}
            if positive:item["optical"]={k:gt[k] for k in ("inner","edge")}
            if "pair" in r["estimates"] and r["estimates"]["pair"].get("previous"):
                other=inspect(r["estimates"]["pair"]["previous"],gt,z)
                row=item["results"]["pair"]
                row["joint"]=row["joint"] and other["joint"]
            records.append(item)
    return records

def percent(a):
    if not a:return None
    return np.percentile(a,[50,90,100],axis=0).round(4).tolist()

def summary(rows):
    objects=[r for r in rows if r["positive"]]
    neg=[r for r in rows if not r["positive"]]
    keys=sorted(set().union(*(set(r["results"]) for r in rows)))
    result={}
    for k in keys:
        pos=[r["results"][k] for r in objects if k in r["results"]]
        bad=[r["results"][k] for r in neg if k in r["results"]]
        count=lambda a,key:sum(int(r.get(key,False)) for r in a)
        result[k]=dict(n=len(pos),returned=count(pos,"returned"),lwh=count(pos,"good"),
            joint=count(pos,"joint") if any("joint" in r for r in pos) else None,
            volume=count(pos,"volume_ok"),max_pct=percent([r["max_pct"] for r in pos if "max_pct" in r]),
            center_mm=percent([r["center_error_mm"] for r in pos if "center_error_mm" in r]),
            large=sum(r.get("max_pct",0.)>=10. for r in pos),returned_location=count(pos,"location_return"),
            located=count(pos,"located"),negatives=len(bad),false_box=count(bad,"returned"),
            false_surface=count(bad,"location_return"),runtime_ms=percent([r["ms"] for r in pos if r.get("ms") is not None]),
            reasons=dict(Counter(str(r["reason"]) for r in pos if not r.get("returned"))))
    optics={}
    for region in ("inner","edge"):
        data=[r["optical"][region] for r in objects]
        n=sum(v["trusted"] for v in data)
        optics[region]=dict(trusted=n,total=sum(v["pixels"] for v in data),bad=sum(v["bad_1px"] for v in data),
            mae_px=sum(v["trusted"]*(v["mae_px"] or 0.) for v in data)/max(1,n))
    return dict(hw_found=sum(v["hw"] for v in objects),hit=sum(v["match"] for v in objects),
                objects=len(objects),negative=len(neg),hw_negative=sum(v["hw"] for v in neg),
                performance=result,disparity=optics)

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("series")
    ap.add_argument("label")
    ap.add_argument("--groups",type=int,nargs="+",choices=range(8),default=list(range(8)))
    a=ap.parse_args()
    require(a.label.isalnum() and len(set(a.groups))==len(a.groups),"invalid run")
    root=folder(a.series)
    records=read(root,a.groups,a.label)
    report=summary(records)
    ranges={str(z):summary([r for r in records if r["distance"]==z]) for z in DIST}
    print("HW",report["hit"],"/",report["objects"],"controls",report["hw_negative"],"/",report["negative"])
    for k,r in report["performance"].items():
        print(k,r["n"],r["returned"],r["lwh"],r["joint"],r["false_box"],r["max_pct"])
    result=root/("scores_"+a.label+"_"+"".join(str(k) for k in a.groups)+".json")
    print(result.name,store(result,dict(summary=report,by_distance=ranges,details=records,
                                       synthetic=True,metric=sha(Path(__file__))),True))
