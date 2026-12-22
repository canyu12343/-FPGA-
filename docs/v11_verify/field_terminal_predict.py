"""Experimental terminal-edge diagnostic on measured development packets only."""
import argparse,time
from dev_pixels import Path,sha,store,stamp,require,cv2
from hallway_replay import groups,m
from geometry_v11 import field_rim as rim,field_support,panels,upright,facet_edges,field_triplet,burst
import hallway_replay,udp_contest_v9,tangent_cuboid_v9
from hallway_audit import local
from field_receipts import session

METHODS=("strongest","physical","triplet")


def versions():
    packages=[rim,field_support,panels,upright,facet_edges,m,field_triplet,burst,
              hallway_replay,udp_contest_v9,tangent_cuboid_v9]
    return {p.name:sha(p) for p in (Path(__file__),*(Path(pkg.__file__) for pkg in packages))}


def record(result):
    box=result["box"]
    values={k:box[k] for k in ("dims","volume_cm3","rig_range_mm")}
    require(box["accuracy_verified"] is False,"invalid certification")
    for name in ("transition","max_pair_gap_px","observations"):
        if name in result:values[name]=result[name]
    return values


def compare(frames,cam):
    def old():
        (n,b,_,v),sd,_=field_support.estimate(frames,cam)
        return upright.run(rim.data8(frames),cam,"depth","ridge",
                           desk=((n,b,panels.tangent(n),v),sd))
    row={}
    def triplet():
        result=field_triplet.inspect(frames,cam)
        return dict(result,box=result["candidate"])
    for tag,fn in zip(METHODS,(old,lambda:rim.solve(frames,cam),triplet),strict=True):
        begin=time.perf_counter()
        try:row[tag]=record(fn())
        except m.NUMERIC as exc:row[tag]=dict(reason=str(exc)[:84])
        row[tag]["ms"]=round(1.e3*(time.perf_counter()-begin),2)
    return row


def predict(source):
    base=session(source)
    cv2.setNumThreads(1)
    files=versions()
    output={}
    for key,frames,cam in groups(source):
        require(key not in output,"duplicate group")
        output[key]=compare(frames,cam)
        print(key[:9],*(f"{k}={v.get('reason') or 'candidate'}" for k,v in output[key].items()),flush=True)
    require(output and versions()==files,"missing observations or changed code")
    dest=local(base/"diagnostics"/("terminals_"+stamp()+".json"))
    digest=store(dest,dict(sources=files,development_only=True,accuracy_verified=False,rows=output))
    store(dest.with_suffix(".seal.json"),dict(sha256=digest,methods=METHODS))
    print(dest.name,digest)


if __name__=="__main__":
    cmd=argparse.ArgumentParser(description=__doc__)
    cmd.add_argument("source")
    predict(**vars(cmd.parse_args()))
