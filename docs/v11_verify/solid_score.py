"""Compare fitted spans, volume and range after the entire prediction series is sealed."""
from entry_score import all_inputs,observation,inspect,table
from solid_predict import (MODES,pins,get,acquire,output,require,store,sha,np,Path,argparse,SIZE)


def gather(series,label):
    root,_,proof=acquire(series)
    parent=all_inputs(series,"A",root,proof)
    digest=pins()
    sealed=[]
    for k,(checksum,original) in enumerate(parent):
        path=output(root,k,label)
        data=get(path)
        require(data["development"] and not data["physical"] and data["source"]==checksum and
                data["pins"]==digest,"unsealed fit")
        group=[]
        for a,r in zip(original,data["rows"],strict=True):
            require(set(r["values"])==set(MODES) and all(a[key]==r[key] for key in
                ("group","index","frame","background")),"crossed estimate")
            for mode,v in r["values"].items():
                if not v.get("box"):continue
                require(v["variant"]==mode and v["frame"]==a["frame"] and not v["accuracy_verified"] and
                        not v["inherited_dimensions"] and not v["box"]["accuracy_verified"] and
                        v["depth_proof"]["cells"]>=4 and v["stats"]["converged"],"invalid measurement")
            values=dict(r["values"],fixed=a["values"]["fixed"],quick=a["values"]["envelope"])
            group.append(dict(r,values=values))
        sealed.append((sha(path),group))
    return root,proof,sealed


def score(series,label):
    root,proof,data=gather(series,label)
    rows=[]
    for _,group in data:
        for r in group:
            i,k=r["index"],r["group"]
            obj=observation(series,k,i,proof["camera"])
            item=dict(group=k,index=i,z=obj[1] if obj else 0,positive=bool(obj))
            for name,v in r["values"].items():
                item[name]=inspect(v,*obj) if obj else dict(returned=bool(v.get("box")),
                                    reason=v.get("reason"),ms=v.get("ms"))
            rows.append(item)
    report=table(rows,series)
    for name,v in report.items():
        yes=[r[name] for r in rows if r["positive"] and r[name].get("returned")]
        if yes:
            v["signed"]=np.median([r["signed"]+[r["volume"]] for r in yes],axis=0).round(5).tolist()
        print(name,v.get("signed"),v["err_percent"],v["reasons"])
    path=root/("solid_score_"+label+".json")
    checksum=store(path,dict(physical=False,development=True,
              inputs=[x for x,g in data],rows=rows,report=report,
              code=[sha(Path(__file__)),sha(Path(__file__).with_name("entry_score.py"))]),True)
    print("SCORED",checksum)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("series",choices=SIZE)
    p.add_argument("label")
    score(**vars(p.parse_args()))
