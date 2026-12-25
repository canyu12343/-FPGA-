"""Replay predeclared fallback policies on sealed development predictions."""
from support_score import load_trials,model,sha,Path,get,store,require,WORK,np,argparse,stats,LEVELS
from geometry_v11 import recovery_policy as policy


def evaluate(key,label,total):
    # Decide all routes before loading any scores.
    raw,hashes=load_trials(key,label,total)
    chosen=[]
    for v in raw:
        cur={}
        for mode in policy.POLICIES:
            views=v["views"]
            attempted=["native"]
            def lookup(k):
                attempted.append(k)
                return views[k]
            value,chosen_view=policy.decide(views["native"],lookup,mode)
            require(value is views[chosen_view],"mixed views")
            cur[mode]=dict(source=chosen_view,attempted=attempted,
                           ms=sum(views[k]["ms"] for k in attempted))
        chosen.append(dict(i=v["i"],choices=cur))
    pin=WORK/("support_score_%s_%s.json"%(key,label))
    result=get(pin)
    require(hashes==result["source"] and not result["physical"] and
            result["code"]==sha(Path(__file__).with_name("support_score.py")),"score provenance")
    report={}
    for mode in policy.POLICIES:
        rows=[]
        for v,r in zip(chosen,result["records"],strict=True):
            require(v["i"]==r["i"],"replay order")
            m=v["choices"][mode]
            rows.append(dict(r[m["source"]],**m))
        by_range={str(z):stats([r for r in rows if r["z"]==z]) for z in LEVELS
                  if any(r["z"]==z for r in rows)}
        s=stats(rows)
        s.update(retried=sum(len(r["attempted"])>1 for r in rows),
                 returned=sum(r["source"]!="native" for r in rows),
                 joint_vol=sum(r.get("size_d",False) and r["vol_ok"] for r in rows))
        report[mode]=dict(summary=s,bands=by_range)
        print(key,mode,*(s[p] for p in ("fits","LWH_D","joint_vol","over10","negative_outputs",
              "retried","returned")),[v["LWH_D"] for v in by_range.values()],s["max_dimension_pct"],s["cost_ms"])
    output=WORK/("recovery_%s_%s.json"%(key,label))
    print("SCORED",store(output,dict(source=hashes,physical=False,summary=report,choices=chosen,
           scorer=sha(Path(__file__)),score=sha(pin),policy=sha(Path(policy.__file__))),True))


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("key")
    ap.add_argument("label")
    ap.add_argument("total",type=int)
    evaluate(**vars(ap.parse_args()))
