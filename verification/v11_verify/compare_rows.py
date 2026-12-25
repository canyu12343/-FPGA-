"""Run only TRAIN. Separate the source of labels from all FPGA gate computations."""
from dev_pixels import (cam_ok,observations,WORK,sha,store,require,INPUT_SHA,time,Path,get)
from geometry_v11 import row_modes as modes
import argparse

def predict(path):
    rows=[]
    code=sha(Path(modes.__file__))
    t=time.perf_counter()
    for i,key,cam,a in observations("vga"):
        cam_ok(a,cam)
        fields=modes.run(*a[2:])
        rows.append(dict(i=i,source=key,box=fields))
        if not i%80:print("frame",i,"elapsed",round(time.perf_counter()-t,2),flush=True)
    require(sha(Path(modes.__file__))==code and len(rows)==572,"input drift")
    print(store(path,dict(train_only=True,physical=False,data=INPUT_SHA,candidates=rows,source=code)))

def score(path):
    from score_regions import calculate
    pred=get(path)
    require(pred["source"]==sha(Path(modes.__file__)),"changed predictor")
    scores=calculate(pred,Path(modes.__file__))
    a=get(WORK/"admission.json")
    for row,old in zip(pred["candidates"],a["rows"],strict=True):
        h=row["box"]["legacy_cell"]
        require((h[0][:4] if h else None)==old["strict"]["box"],"E92 mismatch")
    print("method located any4 controls E92_first union 0.5/1/2/3m")
    for k,v in scores.items():
        print(k,*[v[x] for x in ("located","any4","negative","keep","union","500","1000","2000","3000")])
    store(path.with_suffix(".scored.json"),dict(scores=scores,input=sha(path)),True)

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("mode",choices=("predict","score"))
    ap.add_argument("id")
    args=ap.parse_args()
    require(args.id.isalnum(),"run")
    (predict if args.mode=="predict" else score)(WORK/("rows"+args.id+".json"))
