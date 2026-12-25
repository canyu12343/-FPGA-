"""Unlabelled blank-to-parcel trials from the engineering RTL streams.

Only the acquisition schedule tells us which view is a declared blank. The
stage does not read dimensions, camera pitch, foreground masks or outcomes.
Groups in Burst1 are separate runs with separate time counters, so only
the pure numerical algorithm is exercised across those groups.
"""
from handling_predict import (folder,Path,time,get,store,sha,require,restore,cv2,np,source,
    argparse,m,table_native,native,reference,fs,coupled,checksums)
from geometry_v11 import bench_plane as plane,bench_entry as entry
from range_stream import identity
from burst_stream import context

SIZE={"Range1":8,"Burst1":16,"Move1":8,"Handle1":28}
METHODS=("fixed","plane","outline","envelope","rays")


def pins():
    return dict(base=checksums(),code={p.name:sha(p) for p in
        (Path(__file__),Path(plane.__file__),Path(entry.__file__))})


def acquire(series):
    root=folder(series)
    first=get(root/"group_00/summary.json")["inputs"]
    if series in ("Move1","Handle1"):
        geom,proof,_=source(root)
    else:
        _,_,geom,_,_,proof=(identity if series=="Range1" else context)(first["key"])
    require(first==proof and proof["generated_in_memory"] and not proof["physically_captured"],"source")
    return root,geom,proof


def plan(series,k):
    if series=="Range1":
        for j in (0,3,6):
            yield (k,[j]),[(k,j+1),(k,j+2)]+([(k,9)] if j==6 else [])
    if series=="Burst1":
        yield (3*k,list(range(1,9))),[(3*k+1,8),(3*k+2,8),(3*k+1,9)]
    if series=="Move1":
        yield (k,[0]),[(k,j) for j in range(1,8)]+[(k,9)]
    if series=="Handle1":
        yield (k,list(range(8))),[(k,j) for j in (15,39,41)]


def intake(root,proof,k,series):
    summary={}
    for (g,indices),items in plan(series,k):
        for i in [g]+[j for j,_ in items]:
            if i in summary:continue
            f=root/("group_%02d"%i)/"summary.json"
            data=get(f)
            require(data["k"]==i and data["inputs"]==proof and
                  len(data["frames"])==(42 if series=="Handle1" else 10),"changed raster")
            summary[i]=(data["frames"],sha(f))
    return summary


def versions(d):
    return {str(k):checksum for k,(_,checksum) in d.items()}


def initialize(geom,frames,background,refine):
    if len(frames)==8:return plane.Setup.capture(geom,frames,refine=refine)
    require(len(frames)==1,"unexpected reference")
    return plane.Setup(m.camera(geom),background,*m.planes(frames[0])[2:],refine=refine)


def run_view(geom,f,background,refs,key,live):
    cv2.setRNGSeed(472)
    np.random.seed(472)
    t=time.perf_counter()
    try:
        geom.identity(f)
        cam=m.camera(geom)
        data=m.planes(f)
        if key=="fixed":
            fit,_=reference.solve(data,cam,background)
            v=coupled.prepare(fit,data,cam)
            require(v["standalone"],"did_not_converge")
        else:
            desk=refs[key!="plane"]
            if isinstance(desk,str):raise ValueError("empty:"+desk)
            method="rays" if key=="plane" else key
            if live:v=entry.read(desk,geom,f,method)
            else:v=entry.estimate(desk,data,method)
    except m.NUMERIC as e:
        return dict(reason=str(e)[:80],ms=(time.perf_counter()-t)*1000)
    dt=1000*(time.perf_counter()-t)
    require(v["box"] and v["accuracy_verified"] is False and not v.get("inherited_dimensions") and
        v["depth_proof"]["cells"]>=4,"invalid result")
    if live and key!="fixed":
        require(v["frame"]==m.identity(f) and v["empty"]==refs[key!="plane"].origin,"wrong source")
    proof=fs.depth_proof(v["box"],data,cam)
    require(all(v["depth_proof"][k]==proof[k] for k in ("agree","cells","trusted")),"depth disagreement")
    return dict(box=v["box"],method=key,ms=dt,frame=m.identity(f),proof=proof,
           initial=v.get("initial"),stats=v.get("stats"),verified=False)


def trial(series,k,geom,root,streams):
    def sample(group,index):
        return restore(root/("group_%02d"%group),streams[group][0][index],geom)
    records=[]
    for (t,blank),cases in plan(series,k):
        frames=[sample(t,i) for i in blank]
        back=fs.prepare(frames,geom) if len(frames)==8 else tuple(x.astype("f") for x in m.planes(frames[0])[:2])
        refs={}
        timing=[]
        for opt in (False,True):
            start=time.perf_counter()
            try:refs[opt]=initialize(geom,frames,back,opt)
            except m.NUMERIC as exc:refs[opt]=str(exc)[:80]
            timing.append(1000.*(time.perf_counter()-start))
        for g,i in cases:
            f=sample(g,i)
            live=series=="Handle1"
            keys=list(METHODS)
            spin=(i+g)%len(keys)
            results={key:run_view(geom,f,back,refs,key,live) for key in keys[spin:]+keys[:spin]}
            records.append(dict(group=g,index=i,frame=m.identity(f),background=[m.identity(u) for u in frames],
                    processing=timing,values=results,live_protocol=live))
    return records


def output(root,k,label):
    require(label.isalnum(),"label")
    return root/("entry_%s_%02d.json"%(label,k))


def run(series,label,groups):
    cv2.setNumThreads(1)
    require(native.attach() and table_native.attach(),"kernels")
    root,geom,proof=acquire(series)
    frozen=pins()
    for k in groups:
        require(0<=k<SIZE[series],"index")
        src=intake(root,proof,k,series)
        out=output(root,k,label)
        if out.exists():
            old=get(out)
            require(old["pins"]==frozen and old["identity"]==versions(src),"stale")
            continue
        rows=trial(series,k,geom,root,src)
        require(frozen==pins(),"source changed")
        digest=store(out,dict(pins=frozen,identity=versions(src),rows=rows,
                           generated=True,physical=False,cam=m.camera(geom)),True)
        print("SEALED",series,k,digest,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series",choices=SIZE)
    p.add_argument("label")
    p.add_argument("--groups",type=int,nargs="+",required=True)
    run(**vars(p.parse_args()))
