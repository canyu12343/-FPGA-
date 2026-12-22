"""Unlabeled reconstruction on sealed continuous bench trials. Geometry only.

The only schedule hints are an empty-table acquisition and the times when
an operator would press 'measure' or confirm another view of the same item.
Neither motion nor trajectory truth is supplied to the estimators.
"""
from range_predict import restore,folder,deps,get,sha,Path,require,store,time,np,cv2,argparse
from geometry_v11 import moving_fit as motion,same_exposure as cold,measure as m
from geometry_v11 import fixed_session as fs,consensus_shot,coupled,reference,table_native
from geometry_v10 import box_native_v10 as native
from geometry_v11.panels import need


def checksums():
    root=Path(cold.__file__).parent
    extra=("coupled.py","follow.py","fixed_session.py","burst.py","stationary.py","consensus_shot.py",
          "edge_motion.py","direct_box.py","silhouette.py","current_shape.py","in_frame_fit.py",
          "moving_fit.py","table_native.py","optical_table.cpp","same_exposure.py",
          "support_views.py","recovery_policy.py")
    return dict(deps=deps(),algorithm={p.name:sha(p) for p in (Path(__file__),
        Path(__file__).with_name("range_predict.py"),native.MODULE,table_native.MODULE,
        *(root/name for name in extra))})


def attempt(fn,*args):
    t=time.perf_counter()
    cv2.setRNGSeed(472)
    np.random.seed(472)
    try:
        value=fn(*args)
        keep={k:value[k] for k in ("box","previous","reason","support","method","error","association",
                      "depth_proof","checks","accuracy_verified","consensus","inherited_dimensions",
                      "source_frame","route","retry_reason","frame","steps","standalone") if k in value}
    except m.NUMERIC as e:
        keep=dict(reason=str(e)[:96])
    return dict(keep,ms=1.e3*(time.perf_counter()-t))


def static(frames,geom,refcam):
    data=frames[-1]
    fixed=None
    def ref_hold():
        nonlocal fixed
        need(refcam is not None,"no_empty_reference")
        if len(frames)==8:
            x=coupled.single(frames,geom,refcam)
        else:
            need(len(frames)==1,"schedule")
            points=m.planes(data)
            cam=m.camera(geom)
            result,private=reference.solve(points,cam,refcam)
            x=coupled.prepare(result,points,cam),private
        fixed=x
        if x[0]["standalone"]:return x[0]
        return dict(standalone=False,reason="pending")
    item=dict(single=attempt(cold.review,data,geom),bench=attempt(ref_hold))
    if len(frames)==8:item.update(burst=attempt(consensus_shot.solve,frames,geom))
    for name,v in item.items():
        if "error" in v:need(v.get("box") is None,"fault with measurement")
        if v.get("frame"):require(v["frame"]==m.identity(data),"crossed capture")
        if v.get("box"):
            require(not v["box"]["accuracy_verified"] and not v.get("inherited_dimensions"),
                    "verified without ruler or measured evidence")
    return dict(values=item,source=m.identity(data)),fixed


def moving(geom,model,frames,fixed,method):
    live=None
    def start():
        nonlocal live
        need(model is not None,"missing_model")
        live=motion.Track(geom,frames[0],model,method,fixed)
        return {}
    initial=attempt(start)
    rows=[]
    for f in frames[1:]:
        val=attempt(live.update,f) if live is not None and not live.failed else dict(reason="lost")
        if val.get("box"):
            require(val["inherited_dimensions"] is False and not val["accuracy_verified"] and
                val["source_frame"]==m.identity(frames[0]) and val["frame"]==m.identity(f),"stale dimensions")
        rows.append(dict(val,source=m.identity(f)))
    return dict(start=initial,rows=rows)


def observation(g,geom,proof,short=False):
    path=g/"summary.json"
    rows=get(path)
    require(rows["inputs"]==proof and len(rows["frames"])==(10 if short else 42) and
            proof["generated_in_memory"] and not proof["physically_captured"],"unverified fixture")
    seq=[]
    for r in rows["frames"]:
        f=restore(g,r,geom)
        if seq:motion.follow.link(m.identity(seq[-1]),m.identity(f))
        seq.append(f)
    cam=m.camera(geom)
    back=None
    start=time.perf_counter()
    why=None
    try:
        if short:back=tuple(a.astype("f") for a in m.planes(seq[0])[:2])
        else:back=fs.prepare(seq[:8],geom)
    except m.NUMERIC as e:why=str(e)[:64]
    first=1 if short else 15
    views=[seq[1:2]] if short else [seq[8:16],seq[32:40]]
    results=[]
    observations=[]
    for frames in views:
        r,s=static(frames,geom,back)
        results.append(r);observations.append(s)
    joint={}
    if not short:
        def combine():
            need(all(o is not None for o in observations),"missing_view")
            return coupled.joint(*observations,cam,linked=True)
        joint=attempt(combine)
    tracks={}
    # No reset after loss. All remaining frames stay in the ledger.
    for name,v in results[0]["values"].items():
        for method in motion.MODES:
            fixed=observations[0] if name=="bench" else None
            tracks[name+"_"+method]=moving(geom,v.get("box"),seq[first:],fixed,method)
    return dict(input=sha(path),rows=[m.identity(f) for f in seq],hashes=[r["hash"] for r in rows["frames"]],
                started=first,blank=why,views=results,joint=joint,tracks=tracks,cam=cam,wall=time.perf_counter()-start)


def source(root):
    meta=get(root/"group_00/summary.json")["inputs"]
    from motion_stream import context as move
    from handling_stream import context as handle
    test=meta.get("family")=="movement"
    _,_,geom,_,_,proof=(move if test else handle)(meta["key"])
    require(proof==meta and (test or meta["experiment"]=="handling_v11"),"source")
    return geom,proof,test


def run(series,label,groups):
    require(label.isalnum() and table_native.attach() and native.attach(),"native libraries")
    cv2.setNumThreads(1)
    root=folder(series)
    geom,proof,short=source(root)
    versions=checksums()
    for k in groups:
        require(0<=k<(8 if short else 28),"index")
        g=root/("group_%02d"%k)
        dst=g/("handling_"+label+".json")
        if dst.exists():
            old=get(dst)
            require(old["sources"]==versions and old["input"]==sha(g/"summary.json"),"stale output")
            continue
        value=observation(g,geom,proof,short)
        require(checksums()==versions,"source changed")
        pin=store(dst,dict(sources=versions,development=True,physical=False,**value),True)
        print("SEALED",k,round(value["wall"],1),pin,flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("series")
    parser.add_argument("label")
    parser.add_argument("--groups",type=int,nargs="+",required=True)
    run(**vars(parser.parse_args()))
