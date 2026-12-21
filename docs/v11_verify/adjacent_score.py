"""Evaluate both reported centers and all dimensions. Explicit refusals stay in the denominator."""
from adjacent_predict import (stamp,group,output,folder,sha,get,store,require,context,TOTAL,
                              FIRST,LAST,PAIRED,SINGLE,argparse)
from adjacent_stream import recipe,wire,POS,NEGATIVE
from motion_score import evaluate,percentile
from collections import Counter


def summary(entries):
    return dict(attempts=len(entries),accepted=sum(e["accepted"] for e in entries),
       passed=sum(e["all"] for e in entries),including_volume=sum(e["volume"] for e in entries),
       reasons=Counter(e["reason"] for e in entries),timing=percentile(entries,"ms"),
       centers=percentile([v for e in entries for v in e["observations"]],"center_mm"),
       peak_dim=percentile([dict(d=max(map(abs,v["size_pct"]))) for e in entries
                  for v in e["observations"] if "size_pct" in v],"d"))


def row(tag,estimate,poses,cam,negative):
    if tag in PAIRED:
        v=estimate["pair"]
        measurements=[dict(v,box=v.get("previous")),v]
    else:measurements=estimate["views"]
    ms=sum(float(v.get("ms",0)) for v in measurements[-1 if tag in PAIRED else 0:])
    ok=all(v.get("box") for v in measurements)
    reason=next((v.get("reason") or "no_result" for v in measurements if not v.get("box")),"returned")
    scores=[evaluate(v,t,cam,8 if negative else 0) for v,t in zip(measurements,poses,strict=True)]
    return dict(accepted=ok,reason=reason,ms=ms,observations=scores,
          all=all(v["pass_all"] for v in scores),volume=all(v["pass_volume"] for v in scores))


def run(name,label):
    require(name.startswith("Front") and label.isalnum(),"series")
    root=folder(name)
    pred=[output(root,label,i) for i in range(TOTAL)]
    history=[get(f) for f in pred]
    signature=stamp()
    records=[group(root,i)/"summary.json" for i in range(TOTAL)]
    _,_,geom,_,cal,proof=context(get(records[0])["inputs"]["key"])
    for i,(res,raw) in enumerate(zip(history,records,strict=True)):
        require(res["input"]==sha(raw) and res["signature"]==signature and res["synthetic"],"changed prediction")
        run=get(raw)
        require(run["inputs"]==proof and run["k"]==i and
                all(sha(raw.parent/v["pixels"])==v["hash"] for v in run["frames"]),"source")
        for item,ix in zip(res["endpoints"],(FIRST,LAST),strict=True):
            v=run["frames"][ix]
            require((item["id"],item["crc"],int(item["tick"]))==(v["seq"],v["crc"],v["tick"]),"binding")
    entries=[]
    for i,r in enumerate(history):
        scenes=[]
        for ix in (FIRST,LAST):
            tag,_,args=list(recipe(i))[ix]
            with wire.generated(tag,args) as key:scenes.append(wire.fixture.parameters(cal,key))
        neg=NEGATIVE[i-POS] if i>=POS else None
        entries.append(dict(i=i,negative=neg,z=int(scenes[1][0][2]),
            methods={key:row(key,r["shots"][key],scenes,geom.cam,neg) for key in SINGLE+PAIRED}))
    meta={}
    for key in SINGLE+PAIRED:
        positive=entries[:POS]
        meta[key]=dict(totals=summary([e["methods"][key] for e in positive]),
          ranges={str(z):summary([e["methods"][key] for e in positive if e["z"]==z]) for z in wire.DIST},
          controls={e["negative"]:e["methods"][key]["reason"] for e in entries[POS:]})
        print(key,meta[key]["totals"],meta[key]["controls"])
    print("SCORE",store(root/("front_score_"+label+".json"),dict(controlled=True,physical=False,
           summary=meta,rows=entries,predictions=[sha(t) for t in pred])))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("name")
    cli.add_argument("label")
    args=cli.parse_args()
    run(args.name,args.label)
