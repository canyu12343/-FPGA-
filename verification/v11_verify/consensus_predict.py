"""Exercise the explicit operator policy without object labels in the prediction loop."""
from burst_predict import (stamp,require,groups,sha,get,store,np,folder,Path,CASES,argparse,restore,
                           context,m,cv2,time,native)
from geometry_v11 import consensus_shot as op


def digest():
    return {**stamp(),**{p.name:sha(p) for p in (Path(__file__),Path(op.__file__))}}


def measure(seq,geom):
    start=time.perf_counter()
    cv2.setRNGSeed(472)
    np.random.seed(472)
    try:return op.solve(seq,geom)
    except m.NUMERIC as ex:return dict(reason=str(ex)[:100],ms=1.e3*(time.perf_counter()-start))


def replay(series,tag):
    require(series.startswith("Burst") and tag.isalnum() and native.attach(),"synthetic source")
    root=folder(series)
    dest=root/("frozen_%s.json"%tag)
    require(not dest.exists(),"choose an unused tag")
    source=get(groups(root,0)[0]/"summary.json")["inputs"]
    _,_,geom,_,_,proof=context(source["key"])
    require(proof==source and proof["generated_in_memory"] and not proof["physically_captured"],"inputs")
    sig=digest()
    records=[]
    for n in range(CASES):
        for g in groups(root,n):
            file=g/"summary.json"
            rec=get(file)
            require(rec["inputs"]==source and len(rec["frames"])==10,"raw input")
            frames=[restore(g,r,geom) for r in rec["frames"]]
            estimates=[measure(frames[j:j+8],geom) for j in range(3)]
            records.append(dict(observation=sha(file),predictions=estimates))
        print("COMPLETE",n,flush=True)
    require(sig==digest(),"solver changed")
    print("SEALED",store(dest,dict(synthetic=True,source=sig,records=records,cam=m.camera(geom)),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("tag")
    a=p.parse_args()
    replay(a.series,a.tag)
