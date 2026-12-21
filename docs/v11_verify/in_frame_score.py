"""Score only sealed, source-matched predictions, never read other populations."""
from in_frame_predict import get,store,require,sha,Path,np,folder,sources,arguments,ROUTES
from motion_score import evaluate,percentile,TARGET
from range_stream import fixture,generated,recipe as fixed_recipe
from motion_stream import recipe as move_recipe
from collections import Counter


def check(key,tracking,label,run,pin):
    file=folder(key)/("in_frame_predict_"+run+".json")
    z=get(file)
    require(z["synthetic"] and z["moving"]==tracking and z["inputs"]==label and z["versions"]==pin and
            len(z["groups"])==8,"wrong prediction set")
    prior=[]
    for j,g in enumerate(z["groups"]):
        root=file.parent/("group_%02d"%j)
        s=root/"summary.json"
        b=root/(("track_" if tracking else "predictions_")+label+".json")
        require(sha(s)==g["source"] and sha(b)==g["previous"],"stale records")
        rows=get(s)["frames"]
        prev=get(b)["records" if tracking else "results"]
        require(len(rows)==10 and len(prev)==len(g["frames"])==10-tracking,"invalid record count")
        for i,(row,ref,item) in enumerate(zip(rows[int(tracking):],prev,g["frames"],strict=True),int(tracking)):
            require(row["hash"]==ref["source"]==item["hash"]==sha(root/row["pixels"]) and
                    item["j"]==i and item["id"]["id"]==row["seq"],"swapped record")
        prior.append(prev)
    return file,z["groups"],prior


def summarize(batch,name,base):
    test=[r for r in batch if r["mode"]=="primary"]
    pos=[r[name] for r in test]
    active=[dict(r,abs_size=max(abs(a) for a in r["size_pct"])) for r in pos if r["returned"]]
    both=[r for r in test if r[name]["returned"] and r[base]["returned"]]
    return dict(eligible=len(test),found=len(active),pass_all=sum(r["pass_all"] for r in pos),
        pass_volume=sum(r["pass_volume"] for r in pos),
        center=percentile(pos,"center_mm"),absolute_size=percentile(active,"abs_size"),
        volume=percentile(pos,"volume_pct"),cost=percentile(pos,"elapsed"),
        inherited=sum(r["inherited"] for r in pos),
        controls={k:sum(r[name]["returned"] for r in batch if r["mode"]==k)
                  for k in ("seed","blank","cut","replacement")},
        attempts=sum(r[name]["reason"]!="lost" for r in batch if r["mode"]=="replacement"),
        base=base,paired_len=len(both),gains=sum(r[name]["pass_all"] and not r[base]["pass_all"] for r in both),
        regressions=sum(not r[name]["pass_all"] and r[base]["pass_all"] for r in both),
        lost_passes=sum(not r[name]["returned"] and r[base]["pass_all"] for r in test),
        reasons=Counter(r["reason"] for r in pos))


def score(inputs,moving):
    path,groups,prior=inputs
    rows=[]
    for i,(group,obs) in enumerate(zip(groups,prior,strict=True)):
        recipe=list(move_recipe(i) if moving else fixed_recipe(i))
        for prediction,baseline in zip(group["frames"],obs,strict=True):
            j=prediction["j"]
            tag,hint,params=recipe[j]
            with generated(tag,params) as trial:scene=fixture.parameters(None,trial)
            if moving:
                mode={0:"blank",1:"seed",2:"primary",3:"replacement"}[hint]
                estimates=dict(baseline["estimates"])
            else:
                mode=("primary" if hint in (1,2) else "blank" if scene[-1] else "cut")
                estimates={k:baseline["estimates"][k] for k in ("rigid","live_model")}
            estimates.update(prediction["values"])
            results={k:evaluate(v,scene,group["cam"],2 if mode in ("seed","primary") else 9)
                     for k,v in estimates.items()}
            rows.append(dict(group=i,idx=j,mode=mode,z=params[3],style=tag,**results))
    def totals(data):
        return {k:summarize(data,k,k.split("_")[0]+"_pose" if moving else "live_model") for k in results}
    summary=totals(rows)
    for k,s in summary.items():
        print(path.parent.name,k,s["found"],s["pass_all"],s["pass_volume"],s["absolute_size"],
              s["cost"],s["controls"],s["paired_len"],s["gains"],s["regressions"],s["lost_passes"])
    return dict(all=summary,bands={str(z):totals([r for r in rows if r["z"]==z]) for z in TARGET},
        rows=rows,origin=sha(path),controls=Counter(r["mode"] for r in rows))


def main(label,run,moving,stationary):
    require(moving.startswith("Move") and stationary.startswith("Range") and label.isalnum() and run.isalnum(),"trial")
    pin=sources()
    m=check(moving,True,label,run,pin)
    r=check(stationary,False,label,run,pin)
    values=dict(motion=score(m,True),ranges=score(r,False),synthetic=True,scorer=sha(Path(__file__)))
    print(store(m[0].parent/("in_frame_score_"+run+".json"),values,True))


if __name__=="__main__":main(**arguments())
