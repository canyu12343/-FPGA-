"""Blind numerical step for declared synthetic *development* workbench trials.

Compare the original per-exposure fit and optical table variants. There is
no physical test corpus or external held-out data source in this module.
"""
from entry_predict import (acquire,intake,versions,plan,restore,initialize,native,table_native,fs,m,
    require,get,sha,Path,time,store,cv2,np,argparse,SIZE,pins as base,output as original)
from geometry_v11 import radiometry as rad,bench_solid as solid

MODES=(*solid.MODES,"plane")


def pins():
    files=(Path(__file__),Path(rad.__file__),Path(solid.__file__),rad.MODULE,*rad.SOURCES)
    return dict(base=base(),kernel={p.name:sha(p) for p in files})


def output(root,k,label):
    require(label.isalnum(),"label")
    return root/("solid_%s_%02d.json"%(label,k))


def previous(root,streams,k):
    path=original(root,k,"A")
    v=get(path)
    require(v["pins"]==base() and v["identity"]==versions(streams) and v["generated"] and not v["physical"],
            "missing optical comparison")
    return path,v


def measure(geom,f,ref,method,live):
    t=time.perf_counter()
    try:
        geom.identity(f)
        if isinstance(ref,str):raise ValueError("empty:"+ref)
        data=m.planes(f)
        mode=method if method!="plane" else "rays"
        if live:v=solid.read(ref,geom,f,mode)
        else:v=solid.measure(ref,data,mode)
    except m.NUMERIC as exc:
        return dict(reason=str(exc)[:100],ms=(time.perf_counter()-t)*1.e3)
    dt=(time.perf_counter()-t)*1.e3
    require(v["box"] and not v["accuracy_verified"] and not v["inherited_dimensions"] and
          v["depth_proof"]["cells"]>=4 and v["stats"]["converged"],"solver contract")
    if live:require(v["frame"]==m.identity(f) and v["empty"]==ref.origin,"invalid proof")
    proof=fs.depth_proof(v["box"],data,m.camera(geom))
    require(all(v["depth_proof"][k]==proof[k] for k in ("agree","cells","trusted")),"depth disagreement")
    return dict(v,frame=m.identity(f),ms=dt,variant=method)


def trial(root,geom,streams,series,k,old):
    def sample(g,i):return restore(root/("group_%02d"%g),streams[g][0][i],geom)
    rows=[]
    for (t,blank),cases in plan(series,k):
        frames=[sample(t,i) for i in blank]
        back=fs.prepare(frames,geom) if len(frames)==8 else tuple(x.astype("f") for x in m.planes(frames[0])[:2])
        refs={}
        for opt in (False,True):
            try:refs[opt]=initialize(geom,frames,back,opt)
            except m.NUMERIC as exc:refs[opt]=str(exc)[:80]
        for g,i in cases:
            f=sample(g,i)
            a=old["rows"][len(rows)]
            ids=[m.identity(r) for r in frames]
            require(ids==a["background"] and a["frame"]==m.identity(f) and
                (g,i)==(a["group"],a["index"]),"order mismatch")
            idx=(g+i)%len(MODES)
            results={}
            for key in MODES[idx:]+MODES[:idx]:
                cv2.setRNGSeed(472)
                np.random.seed(472)
                results[key]=measure(geom,f,refs[key!="plane"],key,series=="Handle1")
            rows.append(dict(group=g,index=i,frame=m.identity(f),background=ids,values=results))
    return rows


def run(series,label,groups):
    cv2.setNumThreads(1)
    require(native.attach() and table_native.attach() and rad.attach(),"kernels")
    root,geom,proof=acquire(series)
    frozen=pins()
    for k in groups:
        require(0<=k<SIZE[series],"index")
        streams=intake(root,proof,k,series)
        parent,old=previous(root,streams,k)
        out=output(root,k,label)
        if out.exists():
            v=get(out)
            require(v["pins"]==frozen and v["source"]==sha(parent),"modified")
            continue
        rows=trial(root,geom,streams,series,k,old)
        require(pins()==frozen,"source changed")
        checksum=store(out,dict(development=True,physical=False,source=sha(parent),
                                pins=frozen,rows=rows),True)
        print("SEALED",series,k,checksum,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series",choices=SIZE)
    p.add_argument("label")
    p.add_argument("--groups",type=int,nargs="+",required=True)
    run(**vars(p.parse_args()))
