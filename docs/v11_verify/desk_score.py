"""Align visible-surface measurements only after the complete development run."""
from desk_predict import WORK,require,sha,get,store,INPUT_SHA,Path,fingerprint,MODES,argparse,np
from admission_score import read,iou,LEVELS
from collections import Counter


def pct(a):
    return np.percentile(a,[50,90,95,100]).round(3).tolist() if len(a) else None


def evaluate(entries):
    ok=[s for s in entries if s["found"]]
    hit=[s for s in ok if s["hit"]]
    return dict(cases=len(entries),found=len(ok),hit=len(hit),ms=pct([s["ms"] for s in entries]),
               position_mm=pct([s["mm"] for s in ok if "mm" in s]),
               matching_position_mm=pct([s["mm"] for s in hit if "mm" in s]),
               reasons=Counter(s["reason"] for s in entries))


def run(tag):
    path=WORK/("desk_"+tag+".json")
    a=get(path)
    require(a["source"]==fingerprint() and a["train_only"] and not a["physical"] and
            a["data"]==INPUT_SHA and len(a["rows"])==572,"not an intact dev run")
    labels=[t for t in read() if t["group"]=="vga"]
    fields={}
    for mode in MODES:
        entries=[]
        for t,r in zip(labels,a["rows"],strict=True):
            require(t["i"]==r["i"] and t["identity"]==r["key"],"label mismatch")
            v=r["outputs"][mode]
            s=v["surface"]
            z=t["z"] if t["has"] else None
            row=dict(i=r["i"],z=z,found=s["found"],ms=v["ms"],reason=v["reason"],hit=False)
            if row["found"] and z is not None:
                i=iou(s["roi"],t["bb"])
                row.update(mm=float(np.linalg.norm(np.array(s["xyz"])-t["visible"])),iou=i,hit=i>=.5)
            entries.append(row)
        pos=evaluate([t for t in entries if t["z"]])
        neg=evaluate([t for t in entries if not t["z"]])
        dist={str(z):evaluate([t for t in entries if t["z"]==z]) for z in LEVELS}
        print(mode,pos["found"],pos["hit"],[v["hit"] for v in dist.values()],neg["found"],
                pos["matching_position_mm"],pos["ms"],neg["ms"])
        fields[mode]=dict(positive=pos,negative=neg,distances=dist,rows=entries)
    print("SEALED",store(path.with_suffix(".scores.json"),dict(source=sha(path),score=fields,
                   script=sha(Path(__file__)),native=a["kernels"]),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("tag")
    run(p.parse_args().tag)
