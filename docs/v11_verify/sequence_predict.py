"""Self-starting motion measurements. No labels, trajectory truth or prior scores."""
from motion_light_predict import (get,sha,store,require,Path,cv2,np,argparse,time,
                             source,restore,folder,m,fs,table_native,native,rad,pins as old)
from desk_gate_predict import initialize,pins as bench
from geometry_v11 import desk_sequence as seq

MODES=("raw","spaced","rich")


def pins():
    return dict(moving=old(),cold=bench(),
                here={p.name:sha(p) for p in (Path(__file__),Path(seq.__file__))})


def series(root,geom,proof,short,k):
    g=root/("group_%02d"%k)
    entry=g/"summary.json"
    shots=get(entry)
    ref=get(g/"handling_A.json")
    require(proof==shots["inputs"] and proof["generated_in_memory"] and not proof["physically_captured"]
            and ref["input"]==sha(entry) and ref["development"] and not ref["physical"],
            "unverified input")
    frames=[restore(g,r,geom) for r in shots["frames"]]
    require([m.identity(f) for f in frames]==ref["rows"],"wrong exposure")
    initial=1 if short else 15
    blank=frames[:1 if short else 8]
    cv2.setRNGSeed(472)
    np.random.seed(472)
    first=frames[initial]
    track=None
    begin=time.perf_counter()
    try:
        background=(tuple(a.astype("f") for a in m.planes(blank[0])[:2]) if short else fs.prepare(blank,geom))
        desk=initialize(geom,blank,background,True)
        # Move1 has one declared, synthetic empty view. This option is not
        # exposed to the camera station, which requires all eight exposures.
        if short:desk.origin=m.identity(blank[0])
        start=seq.seed(desk,geom,first)
        track=seq.Sequence(desk,geom,first,start)
    except m.NUMERIC as exc:
        start=dict(frame=m.identity(first),reason=str(exc)[:80])
    seed_ms=1000.*(time.perf_counter()-begin)
    rows=[]
    for f in frames[initial+1:]:
        current=m.identity(f)
        values={}
        if track is not None and not track.lost:
            begin=time.perf_counter()
            try:
                data,base=track.prepare(f)
                ms=1000.*(time.perf_counter()-begin)
                for mode in MODES:
                    t=time.perf_counter()
                    try:result=track.finish(data,base,mode)
                    except m.NUMERIC as exc:result=dict(reason=str(exc)[:80])
                    values[mode]=dict(result,frame=current,ms=ms+1.e3*(time.perf_counter()-t),initial_ms=ms)
                track.lost=not any(v.get("box") for v in values.values())
            except m.NUMERIC as exc:
                values={key:dict(reason=str(exc)[:80],ms=1.e3*(time.perf_counter()-begin)) for key in MODES}
        else:values={key:dict(reason="lost") for key in MODES}
        for item in values.values():
            if not item.get("box"):continue
            require(item["frame"]==current and item["source_frame"]==m.identity(first) and
                not item["inherited_dimensions"] and not item["accuracy_verified"] and
                item["depth_proof"]["cells"]>=4 and item["solid"]["kind"] in ("point","wall","patches"),
                "unsubstantiated update")
        rows.append(dict(source=current,values=values))
    return dict(input=sha(entry),parent=sha(g/"handling_A.json"),first=initial,
                start=dict(start,ms=seed_ms),rows=rows)


def run(name,label,groups):
    require(name in ("Handle1","Move1") and label.isalnum() and table_native.attach() and
            native.attach() and rad.attach(),"setup")
    cv2.setNumThreads(1)
    root=folder(name)
    geom,proof,short=source(root)
    code=pins()
    for k in groups:
        require(0<=k<(8 if short else 28),"index")
        g=root/("group_%02d"%k)
        dest=g/("sequence_"+label+".json")
        if dest.exists():
            rec=get(dest)
            require(code==rec["pins"] and rec["input"]==sha(g/"summary.json")
                    and rec["parent"]==sha(g/"handling_A.json"),"stale inputs")
            continue
        rec=series(root,geom,proof,short,k)
        require(pins()==code,"changed sources")
        digest=store(dest,dict(development=True,physical=False,pins=code,**rec),True)
        print(name,k,rec["start"].get("reason","acquired"),
              sum(bool(v["values"]["spaced"].get("box")) for v in rec["rows"]),digest,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("label")
    p.add_argument("--groups",type=int,nargs="+",required=True)
    run(**vars(p.parse_args()))
