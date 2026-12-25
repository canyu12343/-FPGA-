"""Score after committing all competing diagnostics, with refusals counted."""
from train_io import SIM,Path,get,store,sha,require
from guard_trial import signature,TAGS
from policy_score import geometry,stats,dist,Counter
from texture_transfer import DIR

def compare(rows):
    ins = [r for r in rows if r.get("box", True)]
    out = dict(n=len(ins))
    def ok(row,t):return row.get(t,{}).get("good",False)
    for t in ("raw","previous","now","retained"):
        a = [e[t] for e in ins if t in e]
        out[t] = dict(n=len(a),ok=sum(i["good"] for i in a),max_pct=dist([i["max_pct"] for i in a]),
                      gt10=sum(i["max_pct"]>=10. for i in a),false=sum(t in r and not r.get("box",True) for r in rows))
        if t!="now":
            out[t].update(gained=sum(not ok(e,t) and ok(e,"now") for e in ins),
                          lost=sum(ok(e,t) and not ok(e,"now") for e in ins))
    return out

def score():
    p=SIM/"guarded_a.json"
    saved=get(p)
    require(saved["sources"]==signature() and saved["train_only"] and not saved["physical"],"unbound guard")
    result={}
    for tag in TAGS:
        choices=saved["data"][tag]
        if tag in ("matrix","vga"):
            scored=stats(tag,choices,sha(p))
            old={r["i"]:r for r in get(SIM/f"policy_{tag}_scores.json")["rows"]}
            rows=scored["rows"]
            for r in rows:
                s=old[r["i"]]
                if "now" in s:r["previous"]=s["now"]
        else:
            meta=get(DIR/("texture" if tag=="texture" else "photo")/"cases.json")["rows"]
            rows=[]
            for e in get(SIM/"texture_transfer_scores.json")["rows"]:
                if e["group"]!=tag:continue
                i=e["i"]
                row=dict(i=str(i),z=e["z"])
                h=choices[str(i)]
                a=meta[i]
                m=a["info"]
                ref=dict(center=[0.,0.,m["z"]],dims=m["truth"],yaw=m["yaw"],tilt=m["pitch"],roll=0.,cam=a["cam"])
                if h["state"]!="unresolved":row["now"]=geometry(h,ref,int(m["z"]))
                if "review" in e:row["previous"]=e["review"]
                for key in ("raw","retained"):
                    if key in e:row[key]=e[key]
                rows.append(row)
            scored=dict(rows=rows)
        require(len(rows)==len(choices),"incomplete score")
        groups={"all":rows}
        for z in set(r["z"] for r in rows):groups[str(z)]=[r for r in rows if r["z"]==z]
        if tag=="matrix":groups["720p"]=[r for r in rows if r["z"]>=2000]
        scored["compare"]={k:compare(v) for k,v in groups.items()}
        scored["decisions"]=dict(Counter(h.get("audit",{}).get("decision",h["state"]) for h in choices.values()))
        result[tag]=scored
        a=scored["compare"]["all"]
        print("SUMMARY",tag,a["n"]," ".join(f"{t}={a[t]['ok']}/{a[t]['n']}+{a[t]['false']}"
              for t in ("raw","previous","now","retained")),a["previous"]["gained"],a["previous"]["lost"],scored["decisions"])
    return dict(train_only=True,physical=False,data=result,input=sha(p),score=sha(Path(__file__)))

if __name__=="__main__":print(store(SIM/"guarded_scores.json",score(),True))
