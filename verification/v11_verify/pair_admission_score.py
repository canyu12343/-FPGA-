"""Score only after a sealed set of measured decisions has been written."""
from pair_admission import (DUO,WORK,ROOT,OUT,Path,np,get,sha,seal,store,require,re,argparse)
from range_score import (TARGET,folder,recipe,generated,fixture)
import sys
sys.path.insert(0,str(ROOT/"verification/v10_verify"))
from bundle_score import truth,dimensions,dist


def targets(row,prefix,root,labels):
    if prefix=="analytic":
        g,j=row["key"]
        f=root/("group_%02d"%g)
        data=get(f/"summary.json")
        require(row["source"]==sha(f/("predictions_"+labels+".json")),"source changed")
        k,mode,args=list(recipe(g))[j]
        require(mode==2,"not paired")
        with generated(k,args) as t:
            c,d,*_=fixture.parameters(None,t)
        scene=dict(cam=data["inputs"]["camera"],dims=d,z=args[3],center=c)
        return [scene,scene]
    return [labels[k] for k in row["key"]]


def score(row,ref):
    x,y=ref
    z=x["z"]
    require(y["z"]==z and np.allclose(x["dims"],y["dims"]),"dimensions changed")
    out=dict(z=z,admitted=row["admitted"],prior=row["prior"],checked=row["consistent"])
    if not row["admitted"]:return out
    e=abs(np.asarray(dimensions(row["spans"],x,z)["err_pct"]))
    errors=[]
    for r,d in zip(ref,row["distance"],strict=True):
        gt=np.asarray(r["center"])-[.5*r["cam"]["baseline_mm"],0.,0.]
        errors.append(abs(100.*(d/np.linalg.norm(gt)-1.)))
    peak=float(max(e[:3]))
    return dict(out,maximum=peak,volume=float(e[3]),range=max(errors),joint=bool(max(peak,max(errors))<TARGET[z]),
                full=bool(max(max(e),max(errors))<TARGET[z]))


def summarize(group):
    accepted=[r for r in group if r["admitted"]]
    old=[r for r in accepted if r["prior"]]
    final=[r for r in accepted if r["checked"]]
    require(len(old)==sum(r["prior"] for r in group),"a previously available result was lost")
    def count(rows,k):
        return sum(r[k] for r in rows)
    return dict(n=len(group),old=len(old),old_joint=count(old,"joint"),old_volume_included=count(old,"full"),
                admitted=len(accepted),joint=count(accepted,"joint"),volume_included=count(accepted,"full"),
                checked=len(final),checked_joint=count(final,"joint"),checked_with_volume=count(final,"full"),
                checked_max_dim=dist([v["maximum"] for v in final],(50,90,100)),
                max_dimension_error=dist([v["maximum"] for v in accepted],(50,90,100)))


def run(tag):
    p=WORK/("permit_"+tag+".json")
    require(re.fullmatch(r"[A-Za-z0-9]+",tag) and p.resolve()==p,"tag")
    o=get(p)
    require(o["generated_only"] and o["code"]==seal(),"source changed")
    root=folder(o["series"])
    labels={n:t for n,z,_,t in truth("matrix") if z>=2000}
    results={}
    for group,rows in o["results"].items():
        a=[score(r,targets(r,group,root,o["label"] if group=="analytic" else labels)) for r in rows]
        results[group]=dict(all=summarize(a),bands={str(z):summarize([r for r in a if r["z"]==z])
                               for z in sorted(set(r["z"] for r in a))})
        print(group,results[group]["all"])
    print(store(WORK/("permit_score_"+tag+".json"),dict(prediction=sha(p),score=sha(Path(__file__)),
                 summary=results,actual_camera=False),True))

if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("tag")
    run(p.parse_args().tag)
