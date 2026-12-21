"""Compare compiled rail/ZNCC selection to E92, then score using a separate process."""
from dev_pixels import (cam_ok,observations,WORK,sha,store,require,INPUT_SHA,time,Path,get,np)
from geometry_v11 import row_modes,scene,visible,panels
from geometry_v10 import metric_scene_v10 as mg
import argparse

def sources():
    return {Path(m.__file__).name:sha(Path(m.__file__)) for m in (scene,panels,visible,mg,row_modes)}

def predict(path):
    rows=[]
    code=sources()
    t=time.perf_counter()
    for i,key,cam,a in observations("vga"):
        cam_ok(a,cam)
        q,c=a[2:]
        x,s=scene.foreground(q,c)
        g,meta=scene.admitted(np.where(x,q,np.uint16(0)))
        reference=next(z for k,z in row_modes.choose(q,c) if k=="iqr_switch")
        require(np.array_equal(x,reference),"row reference mismatch")
        e92=next(z for k,z in row_modes.choose(q,c) if k=="legacy")
        seq={k:v for k,v in row_modes.boxes(x)}
        e93=[v for v in seq["cell"] if v[4]>=484]
        require(e93==dict(row_modes.boxes(g!=0))["cell"],"admission mismatch")
        fields=dict(E92=dict(row_modes.boxes(e92))["cell"],E93=e93)
        value=visible.estimate(a,cam)
        v=value["surface"]
        fields["surface"]=[[int(round(u)) for u in v["roi"]]] if v["found"] else []
        rows.append(dict(i=i,source=key,box=fields,support=s,accepted=meta["admissible"],why=value["reason"]))
        if not i%80:print("frame",i,"elapsed",round(time.perf_counter()-t,2),flush=True)
    require(sources()==code and len(rows)==572,"input drift")
    print(store(path,dict(train_only=True,physical=False,data=INPUT_SHA,candidates=rows,
        source=sha(Path(__file__)),code=code)))

def score(path):
    from score_regions import calculate
    pred=get(path)
    require(pred["code"]==sources(),"changed predictor")
    scores=calculate(pred,Path(__file__))
    a=get(WORK/"admission.json")
    for row,old in zip(pred["candidates"],a["rows"],strict=True):
        h=row["box"]["E92"]
        require((h[0][:4] if h else None)==old["strict"]["box"],"E92 mismatch")
    for k,v in scores.items():print(k,dict(v))
    store(path.with_suffix(".scored.json"),dict(scores=scores,input=sha(path)),True)

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("mode",choices=("predict","score"))
    ap.add_argument("id")
    args=ap.parse_args()
    require(args.id.isalnum(),"run")
    (predict if args.mode=="predict" else score)(WORK/("scene"+args.id+".json"))
