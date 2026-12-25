"""Numerical support tests on Q6 TRAIN only. Compare coarse, refit and
existing image alignment of exposed table pixels. Pose/GT is scoring-only.
"""
from train_io import ROOT,OUT,SIM,sha,stamp,Path,require,get,store,np
from geometry_v10.support_probe import plane,refine,angle,FAIL
from stereo_material import inputs
from policy_trial import load_bank,frozen
from time import perf_counter
import sys,re

def pins(tag):
    return dict(frozen(tag),support=sha(ROOT/"software/host_pc/geometry_v10/support_probe.py"),
                test=sha(Path(__file__)),locator=sha(ROOT/"software/host_pc/contest_locator_v9.py"))

def predict(tag):
    start=pins(tag)
    data={}
    for k,h,s,camera in inputs(tag):
        a=dict(raw=h)
        t=perf_counter()
        try:
            raw=plane(s[2],s[3],camera)
            p,sd,_,m,b=raw
            a["coarse"]=dict(n=(-p/np.linalg.norm(p)).tolist(),b=float(b),sigma_px=float(sd),support=m)
            a["ms"]=1000.*(perf_counter()-t)
            t=perf_counter()
            a["refit"]=refine(s[2],s[3],camera,raw)
            a["extra_ms"]=1000.*(perf_counter()-t)
        except FAIL as e:a["error"]=str(e)
        data[k]=a
    require(start==pins(tag) and len(data)==(572 if tag=="vga" else 160),"unbound")
    f=SIM/f"support_{tag}_{stamp()}.json"
    print(f,store(f,dict(train_only=True,physical=False,tag=tag,source=start,rows=data)),flush=True)

def evaluate(name):
    from transfer_train import pose
    from bundle_score import truth,dist
    result=re.fullmatch(r"support_(matrix|vga)_\d{8}_\d{6}_\d{6}",name)
    require(result,"name")
    tag=result[1]
    f=SIM/(name+".json")
    p=get(f)
    require(p["tag"]==tag and p["train_only"] and not p["physical"] and p["source"]==pins(tag),"source")
    bank=load_bank(tag)
    scores=[]
    for k,z,key,m in truth(tag):
        if m is None:continue
        axes,ctr,half,b=pose(m)
        n=axes[2]
        center=ctr-n*half[2]
        row=p["rows"][k]
        include={t:row[t] for t in ("coarse","refit") if t in row}
        for kind,item in bank[k].items():include[kind]=item["seed"]["table"]
        errors={}
        for which,o in include.items():
            u=np.array(o["n"])
            errors[which]=[angle(n,u),abs(float(center@u+o["b"])),abs(o["b"]-b)]
        scores.append(dict(i=k,z=z,key=key,errors=errors))
    groups={"all":scores}
    for z in (500,1000,2000,3000):groups[str(z)]=[r for r in scores if r["z"]==z]
    d={}
    for key,g in groups.items():
        a={"n":len(g)}
        for which in ("coarse","refit","surface","edges"):
            ran=[t["errors"][which] for t in g if which in t["errors"]]
            a[which]=dict(n=len(ran),angle_gap_offset=dist(ran,(50,90,99)))
        pair=[np.array([r["errors"][v] for v in ("coarse","refit","surface")]) for r in g
              if all(v in r["errors"] for v in ("coarse","refit","surface"))]
        a["paired"]=dict(n=len(pair),angle_gap_offset=dist(pair,(50,90)))
        print(tag,key,len(g),[(k,a[k]["n"],a[k]["angle_gap_offset"][0][:2]) for k in ("coarse","refit","surface")])
        d[key]=a
    out=OUT/("assess_"+name+".json")
    print(out,store(out,dict(tag=tag,train_only=True,physical=False,source=sha(f),stats=d,rows=scores,
             extra_ms=dist([r["extra_ms"] for r in p["rows"].values() if "extra_ms" in r])),True))

if __name__=="__main__":
    for token in sys.argv[1:]:
        if token in ("vga","matrix"):predict(token)
        else:evaluate(token)
