"""Ablate pose rejection, cell balancing and moment balancing on matched VGA inputs."""
import os
for key in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","NUMBA_NUM_THREADS","OMP_NUM_THREADS"):os.environ[key]="1"
from surface_context import (ROOT,SIM,OUT,Path,datetime,scenes,read_pixels,check,sha,sources,signature,json,
                             controls,scene,save,np,cv2,collections,argparse,re)
from area_center_v9 import (NAMES,FAIL,propose,estimate,align)
from camera_eval import location
HERE=Path(__file__).resolve()
MODES=("raw_table","registered")
METHODS=["prior"]+[m+"_"+w for m in MODES for w in NAMES]


def inputs():
    pc=("area_center","surface_compete","surface_select","contest_surface","tangent_cuboid",
        "desk_registration","contest_geometry","udp_contest")
    files=[ROOT/"software/host_pc"/(a+"_v9.py") for a in pc]+[HERE,HERE.with_name("surface_context.py"),
          HERE.with_name("camera_eval.py"),ROOT/"software/host_pc/silhouette_v71.py"]
    return dict(sources(),**{f.relative_to(ROOT).as_posix():sha(f) for f in files})


def measure(images,loc,cam):
    pair,q,c=images[:2],*images[2:]
    try:
        world,edges,start,stats=propose(pair,q,c,cam,loc)
    except FAIL as e:return dict(reason=str(e))
    out={}
    for mode in MODES:
        try:
            if mode=="raw_table":sc,pose,quality=world,start,stats
            else:sc,pose,quality=align(pair,q,c,loc,world,edges,start,stats)
            r=estimate(q,c,loc,edges,sc,pose,quality.get("noise",loc["sigma"]))
            out[mode]=dict(r,quality=quality)
        except FAIL as e:out[mode]=dict(reason=str(e))
    return out


def predict():
    pinned=inputs()
    d={}
    for name,row,loc in scenes():
        baseline={k:loc[k] for k in ("found","reason","xyz_mm","u","v","box","evidence") if k in loc}
        data=dict(key=row["key"],shape=row["shape"],raw=row["raw"],prior=baseline)
        if loc["found"]:
            frame=read_pixels(row["raw"])
            data.update(measure(frame,loc,row["cal"]))
            check(signature(frame)==row["raw"],"changed frame")
        d[name]=data
        if len(d)%100==0:print(len(d),flush=True)
    check(len(d)==572 and pinned==inputs(),"incomplete")
    return dict(source=pinned,rows=d,methods=METHODS,train_only=True,physical=False)


def compare(rows):
    valid=[r for r in rows if r["positive"] and r["ok"]]
    stats=dict(n=sum(r["positive"] for r in rows),usable=len(valid),
               missed=sum(r["positive"] and not r["found"] for r in rows),
               false=sum(not r["positive"] and r["found"] for r in rows))
    def distribution(x):
        return np.percentile(x,[50,90,95]).tolist() if x else []
    for key in METHODS:
        active=[r for r in valid if key in r["positions"]]
        old=[r["positions"]["prior"]["surface_mm"] for r in active]
        cur=[r["positions"][key]["surface_mm"] for r in active]
        mixed=[r["positions"].get(key,r["positions"]["prior"]) for r in valid]
        stats[key]=dict(changed=len(cur),scene=distribution([v["surface_mm"] for v in mixed]),
            before=distribution(old),after=distribution(cur),
            signed_median_mm=np.median([v["bias_mm"] for v in mixed],0).tolist() if mixed else [],
            within10=sum(v["surface_mm"]<=10. for v in mixed),
            improved=sum(b<a for a,b in zip(old,cur)),worse=sum(b>a for a,b in zip(old,cur)),
            worse10=sum(b>a+10. for a,b in zip(old,cur)))
    return stats


def score(index):
    out={}
    groups=collections.defaultdict(list)
    env=controls()
    for name,row in json.loads(index.read_bytes())["rows"].items():
        loc=row["prior"]
        scope,group,i=row["key"]
        z,t=scene(row,env)
        record=dict(key=row["key"],z=z,positive=t is not None,found=loc["found"],ok=False,positions={})
        if t and loc["found"]:
            ref,box=t[1][-2:]
            previous=location(loc,ref,box)
            record["ok"]=previous["localized"]
            record["positions"]["prior"]=previous
            for mode in MODES:
                r=row.get(mode,{})
                if "results" not in r:continue
                for name2,a in r["results"].items():
                    v=location(dict(loc,**a),ref,box)
                    check(v["localized"]==previous["localized"] and v["iou"]==previous["iou"],"changed detection")
                    record["positions"][mode+"_"+name2]=v
        out[name]=record
        for label in ("all",group,str(z)):groups[scope+"."+label].append(record)
        groups["range."+str(z)].append(record)
    summary={k:compare(g) for k,g in sorted(groups.items())}
    for k in summary:check(not summary[k]["false"],"unexpected flat detection")
    return dict(index=sha(index),group=summary,rows=out,train_only=True,physical=False,live_change=False)


def run():
    cv2.setNumThreads(1)
    ap=argparse.ArgumentParser()
    ap.add_argument("--check",type=Path)
    args=ap.parse_args()
    if args.check:
        f=args.check.resolve()
        check(f.parent==OUT and re.fullmatch(r"area_center_\d{8}_\d{6}_\d{6}\.json",f.name),"wrong receipt")
        root=SIM/f.stem
    else:
        root=SIM/("area_center_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        root.mkdir()
        f=OUT/(root.name+".json")
    print(root,flush=True)
    data=predict()
    idx=root/"index.json"
    if not args.check:save(idx,data)
    check(json.loads(idx.read_bytes())==data,"changed predictions")
    report=score(idx)
    if not args.check:save(f,report)
    check(json.loads(f.read_bytes())==report,"changed observations")
    for s in ("legacy","transfer","nominal","offset","wire"):
        b=report["group"][s+".all"]
        print(s,b["n"],b["usable"],[(b[key]["changed"],*[round(v,2) for v in b[key]["scene"][:2]]) for key in METHODS])
    print("PASS",f,sha(f))


if __name__=="__main__":run()

