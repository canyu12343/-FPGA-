"""Score after signing the complete inference set. Moved views share their starting box."""
from profile_predict import (signature,get,store,Path,sha,np,require,folder,argparse)
from motion_score import (evaluate,recipe,generated,fixture,summary,TARGET)


def score(tag,label):
    require(tag.startswith("Move") and label.isalnum(),"source")
    root=folder(tag)
    version=signature()
    inputs=[root/("group_%02d"%k)/("profile_"+label+".json") for k in range(8)]
    sets=[get(p) for p in inputs]
    require(all(h["synthetic"] and h["signature"]==version and h["source"]==sha(p.parent/"summary.json")
                for h,p in zip(sets,inputs,strict=True)),"source changed")
    rows=[]
    for j,(p,h) in enumerate(zip(inputs,sets,strict=True)):
        a=get(p.parent/"summary.json")
        for i,(obs,src,(mat,_,args)) in enumerate(zip(h["records"],a["frames"][1:],list(recipe(j))[1:],strict=True),1):
            require(src["hash"]==obs["source"]==sha(p.parent/src["pixels"]) and i==obs["i"] and
                    src["seq"]==obs["frame"]["id"],"mismatched measurement")
            with generated(mat,args) as name:scene=fixture.parameters(None,name)
            record=dict(group=j,i=i,z=args[3])
            for k,val in obs["methods"].items():record[k]=evaluate(val,scene,h["cam"],i)
            rows.append(record)
    methods=("inherited","edges","depth")
    all_rows={k:summary(rows,k) for k in methods}
    common=[r for r in rows if 2<=r["i"]<=7 and all(r[k]["returned"] for k in methods)]
    same={k:summary(common,k) for k in methods}
    bands={str(z):{k:summary([r for r in rows if r["z"]==z],k) for k in methods} for z in TARGET}
    require(len(rows)==72 and all(r[k]["inherited"]==(k=="inherited")
                for k in methods for r in rows if 2<=r["i"]<=7 and r[k]["returned"]),"incorrect declaration")
    for k,d in all_rows.items():print(k,d)
    print("SHARED",len(common),[same[k]["joint"] for k in methods])
    print(store(root/("profile_score_"+label+".json"),dict(all=all_rows,matched=same,bands=bands,
          inputs=[sha(p) for p in inputs],code=sha(Path(__file__)),rows=rows,synthetic=True),True))


if __name__=="__main__":
    c=argparse.ArgumentParser()
    c.add_argument("series")
    c.add_argument("label")
    a=c.parse_args()
    score(a.series,a.label)
