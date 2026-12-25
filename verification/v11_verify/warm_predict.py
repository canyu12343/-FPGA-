"""Self-starting desk reader on sealed, internally generated development inputs."""
import hashlib,inspect
from sequence_predict import (get,sha,store,require,Path,cv2,np,argparse,time,source,restore,
    folder,m,fs,table_native,native,rad,initialize,pins as foundation)
from geometry_v11 import warm_bench as warm,bench_monitor


def pins():
    return dict(base=foundation(),here={p.name:sha(p) for p in (Path(__file__),Path(warm.__file__))},
        confirmation=hashlib.sha256(inspect.getsource(bench_monitor.confirmed).encode()).hexdigest())


def load(root,geom,proof,short,k):
    g=root/("group_%02d"%k)
    entry=g/"summary.json"
    shots=get(entry)
    ref=get(g/"handling_A.json")
    require(proof==shots["inputs"] and proof["generated_in_memory"] and not proof["physically_captured"]
            and ref["input"]==sha(entry) and ref["development"] and not ref["physical"],
            "unverified input")
    frames=[restore(g,r,geom) for r in shots["frames"]]
    require([m.identity(f) for f in frames]==ref["rows"],"wrong exposure")
    blank=frames[:1 if short else 8]
    cv2.setRNGSeed(472)
    np.random.seed(472)
    background=tuple(a.astype("f") for a in m.planes(blank[0])[:2]) if short else fs.prepare(blank,geom)
    desk=initialize(geom,blank,background,True)
    if short:desk.origin=m.identity(blank[0])
    require(desk.origin==m.identity(blank[-1]),"empty origin")
    return frames,desk


def predict(reader,frames,indices):
    rows=[]
    for idx in indices:
        f=frames[idx]
        key=m.identity(f)
        t=time.perf_counter()
        try:value=reader.read(f)
        except m.NUMERIC as exc:
            value=dict(frame=key,ms=1000.*(time.perf_counter()-t),reason=str(exc)[:80],
                inherited_dimensions=False,accuracy_verified=False,route="rejected")
        require(value["frame"]==key and value["accuracy_verified"] is value["inherited_dimensions"] is False,
                "invalid result")
        if value.get("box"):
            require(value["depth_proof"]["cells"]>=4 and bench_monitor.confirmed(value["solid"]),
                "no live proof")
            proof=fs.depth_proof(value["box"],m.planes(f),reader.desk.cam)
            require(all(proof[k]==value["depth_proof"][k] for k in ("cells","agree","trusted")),
                    "unverified current pixels")
        rows.append(dict(idx=idx,value=value))
    return rows


def run(name,label,groups,method,stride):
    require(name in ("Handle1","Move1") and label.isalnum() and table_native.attach() and
            native.attach() and rad.attach() and stride in (1,2,3,4),"setup")
    cv2.setNumThreads(1)
    root=folder(name)
    geom,proof,short=source(root)
    code=pins()
    first=1 if short else 15
    for k in groups:
        require(0<=k<(8 if short else 28),"index")
        g=root/("group_%02d"%k)
        dest=g/("warm_"+label+".json")
        seal=dict(physical=False,development=True,pins=code,method=method,first=first,stride=stride,
                  input=sha(g/"summary.json"),parent=sha(g/"handling_A.json"))
        if dest.exists():
            old=get(dest)
            require(all(old[k]==v for k,v in seal.items()),"stale prediction")
            continue
        frames,desk=load(root,geom,proof,short,k)
        indices=list(range(first,len(frames),stride))
        reader=warm.Reader(desk,geom,method)
        rows=predict(reader,frames,indices)
        require(pins()==code,"changed sources")
        digest=store(dest,dict(seal,empty=desk.origin,rows=rows),True)
        print(name,k,len(rows),sum(bool(r["value"].get("box")) for r in rows),rows[0]["value"].get("reason"),
              rows[0]["value"].get("auxiliary_issue"),digest,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("name")
    p.add_argument("label")
    p.add_argument("--method",choices=("rich","spaced","short","raw"),default="rich")
    p.add_argument("--stride",type=int,default=1)
    p.add_argument("--groups",type=int,nargs="+",required=True)
    run(**vars(p.parse_args()))
