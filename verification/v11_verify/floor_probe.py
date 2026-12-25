"""Lock pixel-only registration before reporting development trials."""
from pathlib import Path
from collections import Counter
import development_bench as db
from dev_pixels import get,store,sha,np,cv2,require,stamp
from geometry_v11 import field_solve,field_rim,measure,field_backdrop,bench_plane
from geometry_v11.quality import metric_floor as mf


def sources():
    return [Path(k.__file__) for k in (mf,mf.fr,mf.fc,field_solve,field_rim,field_backdrop,bench_plane)
           ]+[Path(__file__)]


def inputs():
    cv2.setNumThreads(1)
    require(sha(db.path(db.JOINT_PRED))==db.JOINT_SHA,"sealed inputs")
    prior=get(db.path(db.JOINT_PRED))
    require(prior["source"]==db.jp.versions() and prior["development_only"] and
            not prior["blind_opened"] and len(prior["rows"])==27,"scope")
    for key,frames,cam,bank in db.jp.roster():
        old=prior["rows"][key]
        digest=old["sensor_sha256"]
        require(all(not f.flags.writeable for f in frames) and
                db.jp.previous.first.data_hash(frames)==digest,"camera digest")
        yield key,frames,cam,bank,old
        require(db.jp.previous.first.data_hash(frames)==digest,"mutated observation")


def observation(frames,cam,bank,desc):
    data=field_rim.data8(frames)
    current=mf.Floor.build(desc,cam,mf.fc.observed(frames))
    return mf.compare_all(current,data[:2],bank)


def assess():
    v=db.versions(sources())
    rows={}
    stats=Counter()
    for key,frames,cam,bank,prior in inputs():
        desc=prior["floor"]
        require(key not in rows,"duplicate observation")
        note=dict(digest=prior["sensor_sha256"])
        if "normal" in desc:
            blank,detail=observation(frames,cam,bank,desc)
            note.update(detail)
            try:
                scene=field_solve.match(bank,field_rim.data8(frames),cam,desc)
                note.update(earlier=True)
            except measure.NUMERIC:note.update(earlier=False)
        else:note.update(reason="unknown_floor",earlier=False)
        stats["old"]+=int(note["earlier"])
        stats[note.get("reason","ok")]+=1
        rows[key]=note
    require(len(rows)==27 and v==db.versions(sources()),"input boundary")
    out=db.path("floor_motion_"+stamp()+".json")
    print(out.name,store(out,dict(source=v,rows=rows,development_only=True,
        images=False,blind_opened=False,truth_used=False)),stats)


if __name__=="__main__":assess()
