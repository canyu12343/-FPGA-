"""Use every NIC sample within the complete live stream's first/last receipt.

The counters also advance while the socket is closed. Mixing the closed-port
prefix and suffix into the application's traffic overstates frame loss. A
sampling interval can suggest a correlation but not prove causality.
"""
from pathlib import Path
import sys,json,hashlib,re
from datetime import datetime
ROOT=Path(__file__).resolve().parents[2]
ARCHIVE=ROOT/"board_test_kit/results_v10"
WIRE=ARCHIVE/"wired_20261221_1528"
def need(v,s):
    if not v:raise ValueError(s)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def analyze(session,tag):
    need(re.fullmatch(r"(rowwire|regions)_\d{8}_\d{6}_\d{6}",session)
         and re.fullmatch(r"[a-z0-9_]+",tag),"unexpected id")
    g=WIRE/f"port_{tag}.jsonl"
    u=ARCHIVE/session
    need(g==g.resolve() and u==u.resolve(),"redirect")
    k=u/"frames.jsonl"
    s=u/"summary.json"
    d=json.loads(s.read_bytes())
    meta=json.loads((u/"timing.json").read_bytes())
    need(d["session"]==session and d["source"]==sha(u/"timing.json") and
         meta["hashes"]["frames.jsonl"]==sha(k),"invalid session")
    all_rows=[json.loads(t) for t in g.read_bytes().splitlines()]
    rows=[json.loads(t) for t in k.read_bytes().splitlines()]
    samples=[r for r in all_rows if "qpc" in r]
    need(all_rows[-1].get("complete") and len(rows)==meta["validated"] and len(rows)>1 and
         all(not r["active"] and r["mtu"]==1500 and r["speed"]==1000000000 and
             r["index"]==16 for r in samples),"not a completed passive trace")
    start,stop=rows[0]["seconds"],rows[-1]["seconds"]
    need(all(x["qpc"]<y["qpc"] for x,y in zip(samples,samples[1:])) and
         samples[0]["qpc"]<=start<stop<=samples[-1]["qpc"],"not bracketed")
    scope=[r for r in samples if start<=r["qpc"]<=stop]
    need(len(scope)>10,"too short")
    def delta(a,b):
        z={k:(b[k]-a[k])&0xffffffff for k in ("unicast","multicast","drop","bad")}
        z["seconds"]=b["qpc"]-a["qpc"]
        return z
    gaps=[]
    for a,b in zip(rows,rows[1:]):
        n=(b["frame_id"]-a["frame_id"])&0xffffffff
        need(1<=n<10000,"reset or repeat")
        if n>1:gaps.append(dict(start=a["seconds"]-start,end=b["seconds"]-start,
                                 missing=n-1))
    errors=[]
    for a,b in zip(scope,scope[1:]):
        v=delta(a,b)
        if v["drop"] or v["bad"]:
            errors.append(dict(start=a["qpc"]-start,end=b["qpc"]-start,**v))
    def near(g):
        return any(t["end"]>=g["start"]-.25 and t["start"]<=g["end"]+.25 for t in errors)
    related=sum(q["missing"] for q in gaps if near(q))
    return dict(session=session,tag=tag,reader=sha(Path(__file__)),summary=sha(s),card=sha(g),
            fps=(len(rows)-1)/(stop-start),frames=len(rows),missing=sum(q["missing"] for q in gaps),
            near_discard_interval=related,overlap=delta(scope[0],scope[-1]),ticks=len(scope),
            left_uncounted_s=scope[0]["qpc"]-start,right_uncounted_s=stop-scope[-1]["qpc"],
            entire=delta(samples[0],samples[-1]),errors=errors,gaps=gaps)
if __name__=="__main__":
    a=analyze(*sys.argv[1:])
    p=WIRE/("overlap_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    with p.open("x",encoding="utf8") as f:json.dump(a,f,sort_keys=True,indent=2)
    print(p.name,a["frames"],a["missing"],a["near_discard_interval"],a["overlap"])
