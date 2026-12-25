"""Paired diagnostic review of already committed single/pre-matched results."""
from train_io import require, SIM, OUT, Path, get, sha, store, stamp, np
from static_trial import pins, approved
from bundle_score import truth, dist
from policy_score import geometry
from camera_eval import reference, location
from location_score import summary

def compare(part):
    result=summary(part)
    for arm in ("single","pre","consistent","both_station"):
        measured=[e[arm] for e in part if arm in e]
        result[arm]=dict(n=len(measured),ok=sum(t["good"] for t in measured),
                         max_pct=dist([t["max_pct"] for t in measured]),
                         gt10=sum(t["max_pct"]>=10. for t in measured),
                         axes=dist(abs(np.array([t["err_pct"] for t in measured]))))
    def passed(e,name):return e.get(name,{}).get("good",False)
    result.update(gains=sum(passed(e,"pre") and not passed(e,"single") for e in part),
                  losses=sum(passed(e,"single") and not passed(e,"pre") for e in part))
    return result

def run():
    p=SIM/"static_trial_a.json"
    pred=get(p)
    require(pred["sources"]==pins() and pred["train_only"] and pred["static"] and not pred["physical"],"missing inference")
    old=get(SIM/"guarded_a.json")["data"]["matrix"]
    loc=get(SIM/"refit_matrix_a.json")["data"]
    sources=approved()
    rows=[]
    for k,z,key,m in truth("matrix"):
        r=pred["data"][k]
        a=sources[k][0]
        require(a["sha"]==r["source"] and a["source"]==r["paired"],"incorrect pairing")
        prior=old[k]
        now=r["fit"]["shape"]
        pos=r["fit"]["location"]
        ref,bb=reference(m)[-2:]
        def score(t):
            return location(dict(found=t["found"],reason="rejected",**t.get("position",{})),ref,bb)
        row=dict(i=k,z=z,key=key,positive=True,previous=score(loc[k]),now=score(pos),route=pos["route"],
                 single_state=prior["state"],pre_state=now["state"])
        if prior["state"]!="unresolved":row["single"]=geometry(prior,m,z)
        if now["state"]!="unresolved":row["pre"]=geometry(now,m,z)
        if "single" in row and "pre" in row:
            # Does temporal agreement alone predict accuracy? This is a
            # scoring diagnostic. The product never releases such a rule.
            b,d=(np.array(row[t]["dimensions_mm"]) for t in ("single","pre"))
            gap=float(max(abs(np.log(np.r_[d/b,np.prod(d/b)])))*100.)
            row["disagreement_pct"]=gap
            if gap<1.:row["consistent"]=row["pre"]
            if prior["state"]==now["state"]=="v9_retained":row["both_station"]=row["pre"]
        rows.append(row)
    require(len(rows)==len(pred["data"])==160,"partial comparison")
    groups={"all":rows,"720p":[e for e in rows if e["z"]>=2000]}
    for h in ("carton","white"):
        groups[h]=[r for r in rows if r["key"][0]==h]
    for z in (500,1000,2000,3000):groups[str(z)]=[r for r in rows if r["z"]==z]
    scores={k:compare(p) for k,p in groups.items()}
    for name,value in scores.items():
        print(name,value["n"],[(value[k]["ok"],value[k]["n"]) for k in ("single","pre","consistent","both_station")],
            "+",value["gains"],"-",value["losses"],[value[k]["within10"] for k in ("previous","now")])
    return dict(train_only=True,static=True,physical=False,scorer=sha(Path(__file__)),source=sha(p),summary=scores,rows=rows)

if __name__=="__main__":
    path=OUT/f"static_{stamp()}.json"
    print(path,store(path,run()))
