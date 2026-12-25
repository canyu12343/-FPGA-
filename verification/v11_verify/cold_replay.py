"""One exposure only. No blank input or knowledge of object size or pitch."""
from entry_predict import (acquire,intake,versions,SIZE,plan,restore,sha,store,get,Path,
                           cv2,m,time,argparse,require)
from geometry_v11 import cold_envelope as env,surface_fit as fit
import geometry_v10.profiled_panels as profiled
import rigid_kernels_v9 as rigid
import visible_faces_v9 as visible

VARIANTS=("seed","contours","both","profiles","areas","lines")


def pins():
    sources=(env,m,env.reference,env.reg,env.seed,env.db,env.table_native,
             env.bench_witness,env.bench_optics,fit,fit.mix,fit.surface_alignment,
             fit.surface_native,profiled,rigid,visible)
    return {k.name:sha(k) for k in (Path(__file__),Path(env.__file__).with_name("silhouette.py"),
            env.table_native.MODULE,fit.surface_native.MODULE,*fit.surface_native.SOURCES,
            *(Path(x.__file__) for x in sources))}


def evaluate(data,cam,align):
    start=time.perf_counter()
    try:
        job=fit.initialize(data,cam,align=align)
        table,sd,p,desk=job
        base=table,sd,env.reference.box(p,table,cam),desk["shift_y_px"]
        error=""
    except m.NUMERIC as exc:job,error=None,str(exc)
    ms=(time.perf_counter()-start)*1.e3
    result={}
    for name in VARIANTS:
        now=time.perf_counter()
        try:
            if not job:raise ValueError(error)
            if name in ("areas","lines"):v=fit.compare(data,cam,job,name)
            else:v=env.evaluate(data,cam,base,name)
        except m.NUMERIC as exc:v=dict(reason=str(exc)[:90])
        result[name]=dict(v,ms=ms+1.e3*(time.perf_counter()-now))
    return result


def target(root,label):
    require(label.isalnum(),"new tag needed")
    return root/("envelope_"+label+".json")


def predict(series,label,align):
    require(env.table_native.attach() and fit.surface_native.attach(),"prepare native kernels")
    cv2.setNumThreads(1)
    init=pins()
    root,geom,proof=acquire(series)
    dest=target(root,label)
    require(not dest.exists(),"choose a new tag")
    rows=[];seen=[]
    for k in range(SIZE[series]):
        streams=intake(root,proof,k,series)
        seen.append(versions(streams))
        for _,pairs in plan(series,k):
            for i,j in pairs:
                f=restore(root/("group_%02d"%i),streams[i][0][j],geom)
                geom.identity(f)
                v=evaluate(m.planes(f),m.camera(geom),align)
                rows.append(dict(group=i,index=j,frame=m.identity(f),values=v))
    require(init==pins(),"code changed")
    digest=store(dest,dict(code=init,development=True,physical=False,registered=align,
                     inputs=seen,rows=rows),True)
    print("SEALED",series,digest,flush=True)


def score(series,label,align):
    from parcel_score import projected_target,inspect,check_id,table
    root,geom,proof=acquire(series)
    dest=target(root,label)
    result=get(dest)
    require(result["code"]==pins() and result["registered"]==align and
            result["development"] and not result["physical"],"changed inputs")
    rows=[];expected=[]
    for k in range(SIZE[series]):
        streams=intake(root,proof,k,series)
        require(result["inputs"][k]==versions(streams),"different packets")
        for _,pairs in plan(series,k):
            for i,j in pairs:expected.append((i,j,streams[i][0][j]))
    for (i,j,ref),r in zip(expected,result["rows"],strict=True):
        require((i,j)==(r["group"],r["index"]) and set(r["values"])==set(VARIANTS),"different exposure")
        check_id(r["frame"],ref)
        truth=projected_target(series,i,j,proof["camera"])
        row=dict(group=i,index=j,z=truth[1] if truth else 0,positive=bool(truth))
        for name,v in r["values"].items():
            if v.get("box"):
                require(v["engine"]==env.TAG and not v["accuracy_verified"] and
                not v["inherited_dimensions"] and v["depth_proof"]["cells"]>=4 and
                (env.bench_witness if v["decision"]=="q6" else env.bench_optics).accept(v["relief"]),
                "missing physical support")
            row[name]=(inspect(v,*truth) if truth else dict(returned=bool(v.get("box")),
                       reason=v["reason"],ms=v["ms"]))
        rows.append(row)
    report=table(rows,series)
    print("SCORED",series,store(root/("envelope_score_"+label+".json"),dict(report=report,rows=rows,
        development=True,physical=False,inputs=sha(dest),scorer=sha(Path(__file__))),True),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("action",choices=("predict","score"))
    p.add_argument("series",choices=(*SIZE,"all"))
    p.add_argument("label")
    p.add_argument("--without-registration",action="store_true")
    a=p.parse_args()
    for s in SIZE if a.series=="all" else (a.series,):
        (predict if a.action=="predict" else score)(s,a.label,not a.without_registration)
