"""Common TRAIN images with separate geometric references for location tests."""
from camera_eval import (np,cv2,Path,datetime,ROOT,SIM,OUT,sha,json,check,reference,entries,location,quant,save)
from quality_bank import raster,observations,sources,metadata
from object_transfer import oracle,inputs,decode,VIEWS,protocol
from train_proposals import PACK
from object_wire import record
from object_gold import frame_hash
from test_contest_locator import reference as centered
from contest_thin_surface_v9 import locate as original
import hashlib
HERE=Path(__file__).resolve()
WIRE=OUT/"objects_20261220_190040_397456.json"
TRAIN=SIM/"camera_predictions_20261220_191440_653476"


def dependencies():
    paths=[HERE,WIRE,TRAIN/"predictions.json",HERE.with_name("camera_eval.py"),HERE.with_name("test_contest_locator.py")]
    return {**sources(),**{p.relative_to(ROOT).as_posix():sha(p) for p in paths}}


def signature(pair):
    h=hashlib.sha256()
    for a in pair:h.update(a.tobytes())
    return h.hexdigest()


def legacy_ref(item,shape):
    if not item["info"]["raised"]:return
    if item["group"] in ("carton","white"):
        m=json.loads((PACK/"design.json").read_bytes())["training"][item["index"]]
        c=m["cam"]
        center=m["z"]*np.array([m["du"]/c["fx"],m["dv"]/c["fy"],1.])
        check(tuple(m["size"][::-1])==shape,"invalid resolution")
        x,y,_,xyz,box=reference(dict(m,center=center.tolist(),tilt=m["pitch"],roll=0.))
        if shape==(480,640):
            check(np.allclose(oracle(item)[2],xyz,atol=.03),"inconsistent visible point")
        return xyz,box
    _,xyz,_,box=centered(item["info"],item["cam"],shape)
    return xyz,box


def views():
    receipt=json.loads(WIRE.read_bytes())
    path=SIM/receipt["run"]
    check(record(path)==receipt,"wire inputs")
    roster=inputs()
    for g,idx in VIEWS.items():
        for i,f in zip(idx,decode(path/g,roster,g),strict=True):
            pair=f["left"],f["right"],f["disp_q"],f["conf"]
            item=roster[g,i]
            yield "wire",g,i,item["info"]["z"],pair,item["cam"],legacy_ref(item,pair[0].shape)
    for name,_,pair,_,m,k in entries(TRAIN):
        ref=reference(m)[-2:] if k!="print" else None
        yield "transfer",k,int(name.split("_")[0]),m["z"],pair,m["cam"],ref
    for item,_ in observations():
        pair=raster(item)
        yield "legacy",item["group"],item["index"],item["info"]["z"],pair,item["cam"],legacy_ref(item,pair[0].shape)


def score_one(pred,ref):
    if ref is None:return {"found":pred["found"]}
    return location(pred,*ref)


def stats(rows,method):
    a=[t[method] for t in rows if t["raised"]]
    b=[t[method] for t in rows if not t["raised"]]
    p=[t["scores"] for t in a]
    ok=[i for i in p if i["localized"]]
    return dict(n=len(a),flat=len(b),found=sum(v["found"] for v in p),localized=len(ok),
                flat_found=sum(t["scores"]["found"] for t in b),
                p50_p90_mm=quant(v.get("surface_mm") for v in p),
                p50_p90_localized_mm=quant(v["surface_mm"] for v in ok),
                p50_p90_iou=quant(v.get("iou") for v in p),
                p50_p90_ms=quant(t["prediction"]["ms"] for t in a+b))


def breakdown(rows,methods):
    out={}
    for scope in ("transfer","wire","legacy"):
        a=[r for r in rows if r["scope"]==scope]
        for g in ["all",*sorted({r["group"] for r in a}),*sorted({r["z"] for r in a})]:
            group=[r for r in a if g=="all" or r["group"]==g or g==r["z"]]
            out[scope+"."+str(g)]={k:stats(group,k) for k in methods}
    return out
