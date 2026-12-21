"""Score only after prediction. Report alternative proposals and the original E92 priority."""
from admission_score import iou,WORK,get,read,LEVELS,sha,Path,INPUT_SHA,require,store
from collections import Counter

def calculate(options,predictor=Path(__file__).with_name("region_options.py")):
    targets=[a for a in read() if a["group"]=="vga"]
    old=get(WORK/"admission.json")
    require(sha(predictor)==options["source"] and
            options["train_only"] and not options["physical"] and
            options["data"]==INPUT_SHA==old["inputs"],"wrong prediction")
    acc={}
    for x,t,r in zip(options["candidates"],targets,old["rows"],strict=True):
        require(x["source"]==t["identity"]==r["key"] and x["i"]==t["i"]==r["i"],"wrong frame")
        initial=r["strict"]["box"]
        for k,b in x["box"].items():
            a=acc.setdefault(k,Counter())
            first=b[0][:4] if b else None
            if t["has"]:
                hit=lambda z:iou(z,t["bb"])>=.50
                a["returned"]+=bool(b)
                a["located"]+=hit(first)
                a[str(t["z"])]+=hit(first)
                a["any4"]+=any(hit(row[:4]) for row in b)
                a["keep"]+=hit(initial or first)
                a["unique"]+=hit(first) and not hit(initial)
                a["union"]+=hit(initial) or hit(first)
            else:
                a["negative"]+=bool(first)
                a["combined_negative"]+=bool(initial or first)
    return acc

if __name__=="__main__":
    p=WORK/"region_options_v1.json"
    scores=calculate(get(p))
    print("method  located  any4  controls  E92_first  union  0.5/1/2/3m")
    for k,v in scores.items():
        print(k,*[v[x] for x in ("located","any4","negative","keep","union","500","1000","2000","3000")])
    store(WORK/"region_comparison_v1.json",dict(scores=scores,input=sha(p)),True)
