"""Direct evaluation of the independent panel solver. No truth-bearing inputs reach it."""
from quality_bank import *
from dense_trial import hashes as previous
from tangent_trial import entry,stats
from observed_panels_v9 import assess
from collections import Counter
import argparse
HERE=Path(__file__).resolve()


def hashes():
    files=[HERE,HERE.with_name("test_face_witness.py"),
           *(ROOT/"software/host_pc"/(p+".py") for p in ("observed_panels_v9","face_witness_v9"))]
    return {**previous(),**{p.relative_to(ROOT).as_posix():sha(p) for p in files}}


def witness(r):
    return "witness" in r["local"]["prediction"]


def summary(rows):
    out=stats(rows)
    for name,g in sets(rows):
        out[name]["checked"]=counts([dict(t,score=t["local"].get("score")) for t in g],witness)
        out[name]["declined"]=dict(Counter(r["local"]["prediction"].get("reject","ok")
                                  for r in g if r["local"]["solved"]))
    return out


def audit(r):
    if r["sources"]!=hashes() or r["pin"]!=metadata() or len(r["rows"])!=360:raise ValueError("input change")
    for (item,m),v in zip(observations(),r["rows"],strict=True):
        if entry(item,m,v["local"]["prediction"])!=v:raise ValueError("inconsistent result")
    if summary(r["rows"])!=r["summary"]:raise ValueError("wrong counts")


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("--check")
    a=cli.parse_args()
    cv2.setNumThreads(1)
    if a.check:
        path=Path(a.check)
        r=json.loads(path.read_bytes())
        audit(r)
    else:
        path=OUT/("panels_observed_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
        print(path,flush=True)
        hs=hashes()
        rows=[]
        for item,m in observations():
            floor=(m["plane_n"],m["plane_d"],m["desk_noise_px"]) if m["valid"] else None
            pred=assess(raster(item),item["cam"],floor)
            rows.append(entry(item,m,pred))
            if len(rows)%20==0:print(datetime.now(),len(rows),flush=True)
        r=dict(train_only=True,field_verified=False,station_policy_changed=False,pin=metadata(),
               rows=rows,sources=hs,summary=summary(rows))
        audit(r)
        save(path,r)
    print("PASS measured panels",path,sha(path))
    for k in ("far_vga","carton","white","all"):
        print(k,r["summary"][k])

