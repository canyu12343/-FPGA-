"""Compare current and historical measurements without loading any physical labels.

The experiment uses already sealed optical fits. A separate Window never
restores a lost sequence or generates a new reading over a missing frame.
"""
from handling_predict import (get,sha,store,require,Path,cv2,np,argparse,time,checksums,
    source,restore,folder,m,fs,coupled,reference,motion,table_native,native)
from geometry_v11 import sweep,current_shape


def pins():
    return dict(base=checksums(),driver=sha(Path(__file__)),algorithm=sha(Path(sweep.__file__)))


def start(geom,seq,short,model,bench):
    cam=m.camera(geom)
    fixed=None
    if bench:
        cv2.setRNGSeed(472)
        np.random.seed(472)
        if short:
            back=tuple(a.astype("f") for a in m.planes(seq[0])[:2])
            data=m.planes(seq[1])
            result,private=reference.solve(data,cam,back)
            origin=coupled.prepare(result,data,cam),private
        else:
            back=fs.prepare(seq[:8],geom)
            origin=coupled.single(seq[8:16],geom,back)
        require(origin[0]["standalone"] and
              np.allclose(origin[0]["box"]["corners"],model["corners"],rtol=0.,atol=.001),
              "cannot reproduce reference")
        fixed=current_shape.LiveFit.from_capture(origin,cam)
    frame=fixed.frame if fixed else motion.direct_box.Frame(model,cam)
    return sweep.Window(geom,frame,m.identity(seq[1 if short else 15]),fixed)


def evaluate(geom,seq,short,base,name):
    first=base["started"]
    seed=base["views"][0]["values"][name].get("box")
    ref=base["tracks"][name+"_velocity_retry"]["rows"]
    require(len(ref)==len(seq)-first-1 and first==(1 if short else 15),"invalid track")
    context=None
    why="missing_seed"
    if seed:
        try:context=start(geom,seq,short,seed,name=="bench")
        except m.NUMERIC as exc:why="init:"+str(exc)[:64]
    rows=[]
    for f,raw in zip(seq[first+1:],ref,strict=True):
        ident=m.identity(f)
        require(ident==raw["source"],"foreign frame")
        t=time.perf_counter()
        view=None
        if not raw.get("box"):
            if context:context.clear()
            why="lost_measurement"
        elif context is not None and not context.failed:
            try:
                view=context.append(f,raw)
                why="initial" if len(context.records)<2 else None
            except m.NUMERIC as exc:
                why=str(exc)[:64]
                require(context.failed,"failed open")
        elapsed=1000.*(time.perf_counter()-t)
        methods={}
        for key in sweep.METHODS:
            item=dict(reason=why)
            elapsed2=0.
            if view is not None and why is None:
                t=time.perf_counter()
                try:
                    item=context.solve(view,key)
                    require(item["frame"]==ident and item["source_frame"]==base["rows"][first] and
                        2<=item["samples"]<=24 and item["pooled"] and not item["independent"] and
                        not item["accuracy_verified"] and item["depth_proof"]["cells"]>=4,"pool proof")
                except m.NUMERIC as exc:item=dict(reason=str(exc)[:64])
                elapsed2=1000.*(time.perf_counter()-t)
            methods[key]=dict(item,ms=elapsed+elapsed2)
        rows.append(dict(source=ident,values=methods))
        if context is not None and context.failed:why="lost_pool"
    return rows


def run(series,label,groups):
    require(label.isalnum() and native.attach() and table_native.attach(),"setup")
    cv2.setNumThreads(1)
    root=folder(series)
    geom,proof,short=source(root)
    code=pins()
    for k in groups:
        require(0<=k<(8 if short else 28),"index")
        g=root/("group_%02d"%k)
        origin=g/"handling_A.json"
        a=get(origin)
        path=g/"summary.json"
        inputs=get(path)
        require(a["sources"]==code["base"] and a["input"]==sha(path) and a["development"] and
                not a["physical"] and proof==inputs["inputs"],"unsealed")
        out=g/("sweep_"+label+".json")
        if out.exists():
            prior=get(out)
            require(prior["pins"]==code and prior["source"]==sha(origin),"cannot append stale")
            continue
        seq=[restore(g,r,geom) for r in inputs["frames"]]
        require([m.identity(f) for f in seq]==a["rows"],"identity")
        tracks={name:evaluate(geom,seq,short,a,name) for name in a["views"][0]["values"]}
        require(code==pins(),"sources changed")
        checksum=store(out,dict(development=True,physical=False,pins=code,
                                 source=sha(origin),tracks=tracks),True)
        print("SEALED",k,checksum,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("label")
    p.add_argument("--groups",type=int,nargs="+",required=True)
    run(**vars(p.parse_args()))
