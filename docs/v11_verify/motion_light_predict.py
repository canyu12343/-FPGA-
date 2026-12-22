"""Current-image sparse multi-face integration. No physical labels are accessed.

A failed optical refinement can defer to a fully measured current exposure,
never to the last accepted parcel. Keep both strict and deferred results.
"""
from handling_predict import (get,sha,store,require,Path,cv2,np,argparse,time,checksums,
    source,restore,folder,m,fs,coupled,reference,table_native,native)
from geometry_v11 import moving_panels as opt,current_shape,radiometry as rad

MODES=tuple(opt.METHODS)


def pins():
    files=(Path(__file__),Path(opt.__file__),Path(rad.__file__),rad.MODULE,*rad.SOURCES)
    return dict(base=checksums(),kernel={p.name:sha(p) for p in files})


def start(geom,seq,short,model):
    cam=m.camera(geom)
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
    live=current_shape.LiveFit.from_capture(origin,cam)
    return opt.Polish.fixed(origin,live,cam)


def evaluate(geom,seq,short,base):
    first=base["started"]
    seed=base["views"][0]["values"]["bench"].get("box")
    ref=base["tracks"]["bench_velocity_retry"]["rows"]
    require(len(ref)==len(seq)-first-1 and first==(1 if short else 15),"invalid track")
    context=None
    why="missing_seed"
    if seed:
        try:context=start(geom,seq,short,seed)
        except m.NUMERIC as exc:why="init:"+str(exc)[:64]
    rows=[]
    for j,(f,raw) in enumerate(zip(seq[first+1:],ref,strict=True)):
        ident=m.identity(f)
        require(ident==raw["source"],"foreign frame")
        methods={}
        if raw.get("box"):
            require(raw["frame"]==ident and raw["source_frame"]==base["rows"][first]
                  and raw["inherited_dimensions"] is False and raw["accuracy_verified"] is False
                  and raw["depth_proof"]["cells"]>=4,"unconfirmed fit")
            geom.identity(f)
            data=m.planes(f)
        offset=j%len(MODES)
        for key in MODES[offset:]+MODES[:offset]:
            t=time.perf_counter()
            if not raw.get("box"):val=dict(reason=raw.get("reason") or "lost_measurement")
            elif context is None:val=dict(reason=why)
            else:
                try:val=context.improve(data,raw,key)
                except m.NUMERIC as exc:val=dict(reason=str(exc)[:72])
            dt=1000.*(time.perf_counter()-t)
            if val.get("box"):
                proof=fs.depth_proof(val["box"],data,m.camera(geom))
                require(all(val["depth_proof"][k]==proof[k] for k in ("agree","cells","trusted"))
                    and proof["cells"]>=4 and val["inherited_dimensions"] is False and
                    val["accuracy_verified"] is False and val["improved"]>0,"bad optical proof")
            methods[key]=dict(val,frame=ident,ms=dt,route=raw.get("route"))
        rows.append(dict(source=ident,values=methods))
    return rows


def run(series,label,groups):
    require(label.isalnum() and native.attach() and table_native.attach() and rad.attach(),"setup")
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
        out=g/("motion_light_"+label+".json")
        if out.exists():
            prior=get(out)
            require(prior["pins"]==code and prior["source"]==sha(origin),"cannot append stale")
            continue
        seq=[restore(g,r,geom) for r in inputs["frames"]]
        require([m.identity(f) for f in seq]==a["rows"],"identity")
        votes=evaluate(geom,seq,short,a)
        require(code==pins(),"sources changed")
        checksum=store(out,dict(development=True,physical=False,pins=code,
                                 source=sha(origin),rows=votes),True)
        print("SEALED",k,checksum,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("label")
    p.add_argument("--groups",type=int,nargs="+",required=True)
    run(**vars(p.parse_args()))
