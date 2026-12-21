"""Predeclare predictions on the three explicitly ordered fixture bursts.

No physical dimensions, material, pose or expected ranges enter any estimator.
The independent scorer requires a sealed set for the entire experiment.
"""
from pose_bank import (np,cv2,Path,time,sha,get,store,require,measure as m,native,argparse)
from range_predict import folder,restore,deps
from burst_stream import context,CASES
from geometry_v11 import burst,stationary,fixed_session as fs,coupled as pair,reference
from temporal_v7 import static_pair
from udp_contest_v9 import reliable

OPTIONS={"last":(False,False),"image":(True,False),"depth":(False,True),"both":(True,True)}


def stamp():
    h=Path(m.__file__).parent
    return {**deps(),**{p.name:sha(p) for p in (Path(__file__),native.MODULE,h/"burst.py",h/"fixed_session.py",
                 h/"stationary.py",h/"coupled.py",h/"span_check.py",h/"contour_covariance.py")}}


def checks(frames,geom):
    timings={}
    for name in ("global","tiles","local"):
        t0=time.perf_counter()
        try:
            if name=="global":fs.observe(frames,geom)
            elif name=="tiles":static_pair([(f["left"],f["right"]) for f in frames])
            else:burst.guard(frames,geom)
            reason="accepted"
        except m.NUMERIC as e:reason=str(e)[:80]
        timings[name]=dict(verdict=reason,ms=1.e3*(time.perf_counter()-t0))
    return timings


def load_frames(g,geom,proof):
    path=g/"summary.json"
    a=get(path)
    require(a["inputs"]==proof and len(a["frames"])==10,"incorrect replay")
    frames=[restore(g,v,geom) for v in a["frames"]]
    gates=[checks(frames[j:j+8],geom) for j in range(3)]
    return frames[1:9],dict(source=sha(path),checks=gates,hashes=[r["hash"] for r in a["frames"]])


def gate(value,cam,frames):
    # For every dimension claim, independently require raw, reliable
    # present-tense support in the final native exposure.
    burst.last_supported(value["box"],frames[-1],cam)
    return value["box"]


def solve(data,cam,blank,frames):
    t0=time.perf_counter()
    try:
        cv2.setRNGSeed(472)
        np.random.seed(472)
        val=m.rigid(data,cam)
        if val.get("box"):base=dict(box=val["box"])
        else:base=dict(reason=val.get("reason") or "no_box")
    except m.NUMERIC as exc:base=dict(reason=str(exc)[:80])
    base["ms"]=1.e3*(time.perf_counter()-t0)
    t0=time.perf_counter()
    bundle=None
    try:
        cv2.setRNGSeed(472)
        np.random.seed(472)
        val,p=reference.solve(data,cam,blank)
        value=pair.prepare(val,data,cam)
        box=gate(value,cam,frames)
        bundle=value,p
        fixed=dict(box=box) if value["standalone"] else dict(reason="pending")
    except m.NUMERIC as exc:fixed=dict(reason=str(exc)[:80])
    fixed["ms"]=1.e3*(time.perf_counter()-t0)
    return dict(rigid=base,fixed=fixed),bundle


def linked(obs,cam,views):
    t0=time.perf_counter()
    try:
        if any(v is None for v in obs):raise ValueError("no_source")
        val=pair.joint(*obs,cam,linked=True)
        gate(dict(box=val["previous"]),cam,views[0])
        result=dict(box=gate(val,cam,views[1]),previous=val["previous"])
    except m.NUMERIC as e:result=dict(reason=str(e)[:80])
    return dict(result,ms=1.e3*(time.perf_counter()-t0))


def process(groups,geom,proof):
    streams,audit=zip(*(load_frames(g,geom,proof) for g in groups))
    # The operator chooses a blank first, then two poses of the same object.
    # Gate performance is scored separately from the static reconstruction.
    ref,*views=streams
    blank=fs.prepare(ref,geom)
    inputs=[fs.observe(v,geom) for v in views]
    cam=m.camera(geom)
    alternatives={}
    for k,(light,depth) in OPTIONS.items():
        obs=[]
        values=[]
        for frames,images in zip(views,inputs,strict=True):
            t0=time.perf_counter()
            data=burst.observed(frames,images,light=light,depth=depth)
            dt=1.e3*(time.perf_counter()-t0)
            estimate,p=solve(data,cam,blank,frames)
            obs.append(p)
            values.append(dict(estimate,blend_ms=dt,valid=int(reliable(*data[2:]).sum()),
                               last=m.identity(frames[-1])))
        alternatives[k]=dict(shots=values,pair=linked(obs,cam,views))
    return dict(audit=audit,cam=cam,alternatives=alternatives)


def groups(root,i):
    return [root/("group_%02d"%(3*i+j)) for j in range(3)]


def output(root,label,i):
    return root/("alternatives_%s_%02d.json"%(label,i))


def run(tag,label,entries):
    require(tag.startswith("Burst") and label.isalnum() and native.attach(),"session")
    root=folder(tag)
    _,_,geom,_,_,proof=context(get(groups(root,entries[0])[0]/"summary.json")["inputs"]["key"])
    require(proof["generated_in_memory"] and not proof["physically_captured"],"synthetic only")
    signature=stamp()
    for i in entries:
        src=groups(root,i)
        out=output(root,label,i)
        inputs=[sha(p/"summary.json") for p in src]
        if out.exists():
            old=get(out)
            require(old["inputs"]==inputs and old["signature"]==signature,"prediction changed")
            continue
        print("RUN",i,flush=True)
        result=process(src,geom,proof)
        require(stamp()==signature,"estimator changed")
        print("SEALED",i,store(out,dict(result,signature=signature,inputs=inputs,synthetic=True)),flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("series")
    cli.add_argument("label")
    cli.add_argument("--cases",nargs="+",type=int,choices=range(CASES),default=list(range(CASES)))
    a=cli.parse_args()
    run(a.series,a.label,a.cases)
