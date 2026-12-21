"""Score-free comparisons using signed TRAIN pose banks."""
from pose_bank import source,follow,versions,WORK,sha,get,store,Path,time,require,np,argparse,measure as m
from geometry_v11 import direct_box as db
import sys


def file(tag,group):
    require(tag.isalnum() and group in ("vga","rtl"),"training study")
    return WORK/("direct_"+tag+"_"+group+".json")


def pin(bank,group):
    return {p.name:sha(p) for p in [Path(__file__),Path(db.__file__),source(bank,group)]}


def single(box,cam,data,mode):
    trial=db.solve(box,cam,data,mode)
    if not trial["ended"]:
        trial["reason"]="not_converged"
        trial["trial_box"]=trial.pop("box")
    return trial


def replay(tag,group,methods,code):
    rows=[]
    for i,r,data,cam in follow(tag,group):
        initial=r["base"]
        result={"primary":dict(box=initial.get("box"),reason=initial.get("reason"),ms=r["ms"])}
        for mode in methods:
            if not initial.get("box"):
                result[mode]=dict(reason="missing_initial_shape")
                continue
            start=time.perf_counter()
            try:z=code(initial["box"],cam,data,mode)
            except m.NUMERIC as e:z=dict(reason=str(e)[:70])
            result[mode]=dict(z,ms=1000.*(time.perf_counter()-start))
        rows.append(dict(i=i,camera=cam,group=group,source=r["source"],estimates=result))
        if (i+1)%40==0:print(group,i+1,flush=True)
    return rows


def report(base,labels):
    from contest_score import metric,stats
    groups={}
    for name in base[0]["estimates"]:
        values=[]
        for a in base:
            k=a["estimates"][name]
            r={key:v for key,v in a.items() if key!="estimates"}
            if k.get("box"):r.update(dims=k["box"]["dims"],center=k["box"]["xyz"])
            r.update({n:k[n] for n in ("ms","reason") if n in k and k[n]})
            values.append(metric(r,labels[r["group"],r["i"]]))
        results=stats(values)
        print(name,{k:results[k] for k in ("positive","negative_outputs","fits","LWH_D","LWHV",
                       "max_dimension_pct","over10","cost_ms")})
        groups[name]=dict(summary=results,values=values)
    return groups


def score(p,proof):
    import evaluation_reference as g
    rows=get(p)
    require(rows["pin"]==proof and rows["training"],"missing provenance")
    labels={(r["group"],r["i"]):r for r in g.read()}
    group=report(rows["predictions"],labels)
    print(store(p.with_name(p.stem+"_scores.json"),dict(results=group,reference=sha(g.REF),predictions=sha(p),
              scorer=sha(Path(__file__))),True))


def run(bank,name,group, scoring):
    dst=file(name,group)
    proof=pin(bank,group)
    if scoring:return score(dst,proof)
    require(not dst.exists(),"use a new tag")
    predictions=replay(bank,group,("contours","both"),single)
    require(pin(bank,group)==proof,"changed script")
    print(store(dst,dict(pin=proof,training=True,predictions=predictions),True))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("bank")
    p.add_argument("out")
    p.add_argument("group",choices=("vga","rtl"))
    p.add_argument("--score",action="store_true")
    cli=p.parse_args()
    run(cli.bank,cli.out,cli.group,cli.score)
