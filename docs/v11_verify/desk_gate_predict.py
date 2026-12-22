"""Compare terminal desk/solid evidence with sealed DEV poses; no geometry labels."""
from facet_predict import (acquire,intake,versions,plan,restore,initialize,native,table_native,
    fs,m,require,get,sha,Path,time,store,cv2,np,argparse,SIZE,pins as parent,
    input_group,original)
from geometry_v11 import bench_witness as tiles,bench_optics as optics,solid_wall as wall,relief

BASE=("outline","envelope")
NAMES=tuple(a+"_"+b for a in BASE for b in ("point","tiles","local","optical","wall","patches","combined"))


def pins():
    files=(Path(__file__),Path(tiles.__file__),Path(optics.__file__),Path(wall.__file__))
    return dict(parent=parent(),added={p.name:sha(p) for p in files})


def output(root,k,label):
    require(label.isalnum(),"label")
    return root/("desk_gate_%s_%02d.json"%(label,k))


def verify(data,baseline,ref,mode):
    if not baseline.get("box"):return dict(reason=baseline.get("reason"),ms=baseline["ms"])
    start=time.perf_counter()
    require(ref is not None and baseline["stats"]["converged"] and not baseline["inherited_dimensions"]
            and not baseline["accuracy_verified"] and not baseline["box"]["accuracy_verified"],"invalid source")
    v={}
    try:
        box=baseline["box"]
        if mode=="point":v.update(proof=relief.certify(box,data,ref.table,ref.noise))
        elif mode=="combined":v.update(proof=wall.certify(box,data,ref.table,ref.noise))
        else:
            if mode=="optical":
                result=optics.optical(data,box,ref.table,ref.noise,ref.y)
                passed=optics.accept(result)
            elif mode in ("wall","patches"):
                result=wall.side(box,data,ref.table,ref.noise)
                passed=(wall.accept if mode=="wall" else wall.spread)(result)
            else:
                result=tiles.evidence(box,data,ref.table,ref.noise,local=mode=="local")
                passed=tiles.accept(result)
            v.update(proof=result)
            if not passed:raise ValueError("flat_or_unverified")
        v.update(box=box,depth_proof=baseline["depth_proof"])
    except m.NUMERIC as exc:v.update(reason=str(exc)[:90])
    elapsed=(time.perf_counter()-start)*1000.
    return dict(v,ms=baseline["ms"]+elapsed,gate_ms=elapsed)


def compare(root,geom,proof,series,k):
    streams,oldrows,source=input_group(root,geom,proof,series,k)
    def sample(g,i):return restore(root/("group_%02d"%g),streams[g][0][i],geom)
    rows=[]
    for (b,blank),cases in plan(series,k):
        frames=[sample(b,i) for i in blank]
        bg=fs.prepare(frames,geom) if len(frames)==8 else tuple(a.astype("f") for a in m.planes(frames[0])[:2])
        try:ref=initialize(geom,frames,bg,True)
        except m.NUMERIC:ref=None
        for g,i in cases:
            f=sample(g,i)
            prev=oldrows[len(rows)]
            require(prev["frame"]==m.identity(f) and prev["background"]==[m.identity(f0) for f0 in frames]
                and (prev["group"],prev["index"])==(g,i),"crossed frames")
            cv2.setRNGSeed(472)
            np.random.seed(472)
            data=m.planes(f)
            values={}
            for name in NAMES:
                source_name,mode=name.split("_")
                baseline=prev["values"][source_name]
                if baseline.get("box"):require(baseline["frame"]==prev["frame"],"crossed result")
                values[name]=verify(data,baseline,ref,mode)
            rows.append(dict(group=g,index=i,frame=prev["frame"],values=values))
    require(len(rows)==len(oldrows),"missing row")
    return dict(source=source,streams=versions(streams),rows=rows)


def run(series,label,groups):
    cv2.setNumThreads(1)
    require(native.attach() and table_native.attach(),"kernels")
    root,geom,proof=acquire(series)
    frozen=pins()
    for k in groups:
        require(0<=k<SIZE[series],"index")
        path=output(root,k,label)
        if path.exists():
            data=get(path)
            require(data["pins"]==frozen and data["source"]==sha(original(root,k,"A")),"input changed")
            continue
        row=compare(root,geom,proof,series,k)
        require(pins()==frozen,"changed algorithm")
        print("SEALED",series,k,store(path,dict(development=True,physical=False,pins=frozen,**row),True),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series",choices=SIZE)
    p.add_argument("label")
    p.add_argument("--groups",type=int,nargs="+",required=True)
    run(**vars(p.parse_args()))
