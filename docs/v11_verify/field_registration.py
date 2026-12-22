"""Check dev poses against local empty references by stereo pixels and native support.

Open only empty_ref of the named reference sessions plus dev_tune of the
measured session. No ruler labels, dimensions, angle notes or scene presets
enter the matching or acceptance functions.
"""
import argparse
from dev_pixels import Path,sha,stamp,store,require,cv2
from field_receipts import session,local
from hallway_audit import verify,excluded_empty
from hallway_replay import current,indices,recover,m,field
from geometry_v11 import field_reference as ref,field_support


def bursts(folder,branch):
    require(branch in ("empty_ref","dev_tune"),"unknown input")
    root=local(folder/branch)
    if not root.is_dir():return
    bound,geom,grid=current()
    _,cal=field.manifest()
    maps=indices(grid)
    cam=m.camera(geom)
    for group in sorted(root.iterdir()):
        if not group.is_dir():continue
        meta,hs=verify(group)
        if excluded_empty(group,meta,hs):continue
        require(meta["quality"]["strict_still"] and meta["camera"]==cam and
                meta["expected_pair_sha256"]==cal["fit_sha256"] and
                all(q["frame"]["cal"]==geom.wire.calib_id and
                    q["frame"]["epoch"]==geom.wire.epoch for q in meta["exposures"]),
                "other calibration or motion")
        yield hs,list(recover(group,meta,maps)),cam


def select(bank,frames,cam):
    features=ref.describe(frames)
    rows={}
    valid=[]
    for key,blank in bank.items():
        check=ref.registration(blank.features,features)
        rows[key]=check
        if not check["ok"]:continue
        try:_,verified=blank.check(frames,cam)
        except m.NUMERIC as e:
            check.update(ok=False,reason=str(e))
            continue
        rows[key]=verified
        valid.append((max(u["p90_px"] for u in verified["eyes"]),key))
    best=min(valid)[1] if valid else None
    return dict(matched=best,checks=rows)


def main(measured,reference):
    cv2.setNumThreads(1)
    target=session(measured)
    used=[Path(f) for f in (__file__,ref.__file__,field_support.__file__)]
    source={p.name:sha(p) for p in used}
    bank={}
    failed={}
    for folder in dict.fromkeys((session(reference),target)):
        for key,frames,cam in bursts(folder,"empty_ref"):
            require(key not in bank and key not in failed,"duplicated reference")
            try:bank[key]=ref.Reference(frames,cam)
            except m.NUMERIC as err:failed[key]=str(err)
    table={}
    for key,frames,cam in bursts(target,"dev_tune"):
        require(key not in table,"duplicated group")
        report=select(bank,frames,cam)
        table[key]=report
        name=report["matched"]
        if name:
            evidence=report["checks"][name]
            print(key[:9],name[:9],[round(i["median_px"],3) for i in evidence["eyes"]],
                  [a["confirmed"] for a in evidence["halves"]])
        else:print(key[:9],"no_static_reference")
    require(table and source=={p.name:sha(p) for p in used},"empty run or changed source")
    dest=local(target/"diagnostics"/("registration_"+stamp()+".json"))
    record=dict(eligible_development=len(table),accepted=sum(bool(v["matched"]) for v in table.values()),
                references=list(bank),rejected_references=failed,sources=source,rows=table,
                accuracy_verified=False,development_only=True)
    print(record["accepted"],"/",record["eligible_development"],dest.name,store(dest,record))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("measured")
    parser.add_argument("reference")
    main(**vars(parser.parse_args()))
