"""Compare no-blank reconstruction and a solid-vs-print witness on DEV only.

Rasters have already passed through the physical disparity RTL in simulation.
Both the imaged parcel and the desk are synthetic. Reuse the exact acquisition
schedule and immutable prediction files; never read dimensions or score files.
"""
from solid_predict import (acquire,intake,versions,plan,restore,initialize,native,table_native,
    fs,m,require,get,sha,Path,time,store,cv2,np,argparse,SIZE,pins as original_pins,
    output as original,previous)
from geometry_v11 import facet_edges as edge,relief

BENCH=("outline","envelope","rays","panels")
NAMES=(*edge.MODES,*BENCH)


def pins():
    files=(Path(__file__),Path(edge.__file__),Path(relief.__file__))
    return dict(parent=original_pins(),added={f.name:sha(f) for f in files})


def output(root,k,label):
    require(label.isalnum(),"label")
    return root/("facet_%s_%02d.json"%(label,k))


def input_group(root,geom,proof,series,k):
    streams=intake(root,proof,k,series)
    original_path,_=previous(root,streams,k)
    path=original(root,k,"A")
    data=get(path)
    require(data["development"] and not data["physical"] and data["source"]==sha(original_path) and
            data["pins"]==original_pins(),"parent not sealed")
    return streams,data["rows"],sha(path)


def independent(data,cam):
    results={}
    t=time.perf_counter()
    try:job=edge.prepare(data,cam)
    except m.NUMERIC as e:
        job=None
        why=str(e)[:92]
    common=time.perf_counter()-t
    for name in edge.MODES:
        t=time.perf_counter()
        try:
            if job is None:raise ValueError(why)
            v=edge.solve(data,cam,name,job=job)
        except m.NUMERIC as e:v=dict(reason=str(e)[:92])
        results[name]=dict(v,ms=(time.perf_counter()-t+common)*1000.)
    return results


def qualify(data,v,ref):
    if not v.get("box"):return dict(reason=v.get("reason"),ms=v["ms"])
    t=time.perf_counter()
    require(ref is not None and v["stats"]["converged"] and not v["inherited_dimensions"]
            and not v["accuracy_verified"] and not v["box"]["accuracy_verified"],"unverified parent")
    try:
        proof=relief.certify(v["box"],data,ref.table,ref.noise)
        result=dict(box=v["box"],depth_proof=v["depth_proof"],relief=proof)
    except m.NUMERIC as exc:result=dict(reason=str(exc)[:90])
    return dict(result,ms=v["ms"]+1000.*(time.perf_counter()-t))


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
            values=independent(data,m.camera(geom))
            for name in BENCH:
                baseline=prev["values"][name]
                if baseline.get("box"):require(baseline["frame"]==prev["frame"],"crossed result")
                values[name]=qualify(data,baseline,ref)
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
