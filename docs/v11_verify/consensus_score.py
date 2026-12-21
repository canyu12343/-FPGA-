"""Score the static-request integrator, including every blank and motion request."""
from consensus_predict import digest,require,groups,folder,Path,CASES,store,sha,get,argparse
from burst_score import recipe,generated,fixture,evaluate,summarize,TARGET,Counter


def run(series,tag):
    require(series.startswith("Burst") and tag.isalnum(),"series")
    root=folder(series)
    p=root/("frozen_%s.json"%tag)
    a=get(p)
    require(a["source"]==digest() and a["synthetic"] and len(a["records"])==3*CASES,"sealed predictions")
    motion=Counter()
    blanks=Counter()
    rows=[]
    fail=0
    for i,rec in enumerate(a["records"]):
        entry,mode=divmod(i,3)
        source=groups(root,entry)[mode]/"summary.json"
        require(rec["observation"]==sha(source) and get(source)["k"]==i,"input mismatch")
        first,hold,last=rec["predictions"]
        for reject in (first,last):
            motion[reject.get("reason") or "unexpected"]+=1
            fail+=int(bool(reject.get("box")))
        if mode==0:
            blanks[hold.get("reason") or "unexpected"]+=1
            fail+=int(bool(hold.get("box")))
            continue
        label,s,args=list(recipe(i))[8]
        require(s==mode,"pose")
        if hold.get("box"):
            t=hold["consensus"]
            ids=get(source)["frames"][1:9]
            require(t["selection"]=="q6_only" and t["samples"][-1]==hold["frame"] and
                    [f["crc"] for f in t["samples"]]==[f["crc"] for f in ids] and
                    hold["depth_proof"]["cells"]>=4 and not hold["single_frame"] and
                    not hold["inherited_dimensions"] and not hold["accuracy_verified"],"unsupported geometry")
        with generated(label,args) as name:scene=fixture.parameters(None,name)
        rows.append(dict(evaluate(hold,scene,a["cam"],1),z=args[3],setup=entry,angle=s))
    out=dict(all=summarize(rows),**{str(z):summarize([r for r in rows if r["z"]==z]) for z in TARGET})
    print("responses",out["all"])
    print("joint by distance",{k:v["joint"] for k,v in out.items()})
    print("blank",blanks,"motion",motion)
    print("SCORE",store(root/("frozen_report_%s.json"%tag),dict(aggregate=out,rows=rows,motion=motion,
                 blanks=blanks,false_reports=fail,input=sha(p),scorer=sha(Path(__file__)),synthetic=True),True))
    require(fail==0,"published dimensions for moving or blank test")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series")
    p.add_argument("tag")
    a=p.parse_args()
    run(a.series,a.tag)
