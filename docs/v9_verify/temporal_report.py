"""Independent TRAIN-only postprocessor for two fixed eight-capture jobs.
Never runs stereo, decodes field photos, or changes a measurement policy.
"""
import argparse,json,math,statistics,re,zipfile
from pathlib import Path
from collections import Counter
from temporal_exchange import ROOT,SIM,OUT,plans,sources,sha,encode,require

JOBS={
"near":"9cb0b935bcfacad5b72471f51d5d26a00e57080700f43cf2915ad3aab5efe65a",
"far":"67423bd7bfeddffff88908870fb8554af4651630c93e2b747fe0a2c44fe3468c"}
PATHS={"near":SIM/"order_near_9cb0b935bcfa_A/result.json","far":OUT/"return/order_far_67423bd7bfed.json"}
LIMITS={500:1.,1000:1.5,2000:2.,3000:3.}
METHODS=("last","upper","central","pre")
DEST=OUT.parent/"order_train_v9.json"


def num(x):
    return type(x) in (int,float) and math.isfinite(x)


def integer(x):
    return type(x)==int


def hashed(x):
    return isinstance(x,str) and bool(re.fullmatch("[a-f0-9]{64}",x))


def check_files(zone):
    payload=sources(zone)
    digest=JOBS[zone]
    path=OUT/("PG200_order_"+zone+"_"+digest[:12]+".zip")
    require(sha(path.read_bytes())==digest,"different archive")
    with zipfile.ZipFile(path) as z:
        require(z.namelist()==sorted(payload) and all(z.read(k)==v for k,v in payload.items()),"different input")
    return sha(payload["job.json"])


def count_face(m):
    """Reconstruct only the foreground mask, from the left pinhole and oriented solid."""
    import numpy as np
    c=m["cam"]
    w,h=m["size"]
    theta,yaw=np.deg2rad([m["pitch"],m["yaw"]])
    x=np.array([1.,0.,0.])
    z=np.array([0.,-np.cos(theta),-np.sin(theta)])
    y=np.cross(z,x)
    axes=np.stack((x*np.cos(yaw)+y*np.sin(yaw),y*np.cos(yaw)-x*np.sin(yaw),z))
    origin=-m["z"]*np.array([m["du"]/c["fx"],m["dv"]/c["fy"],1.])
    a=axes@origin
    radii=.5*np.asarray(m["dims"])
    vertices=(np.indices((2,2,2)).reshape(3,-1).T*2-1)*radii@axes-origin
    uv=vertices[:,:2]*[c["fx"],c["fy"]]/vertices[:,2:]+[c["cx"],c["cy"]]
    clipped=bool((uv<1).any() or (uv>=[w-1,h-1]).any())
    l,t=np.maximum(np.floor(uv.min(0)).astype(int)-2,0)
    r,b=np.minimum(np.ceil(uv.max(0)).astype(int)+3,[w,h])
    u=(np.arange(l,r,dtype="f")[None,:]-c["cx"])/c["fx"]
    v=(np.arange(t,b,dtype="f")[:,None]-c["cy"])/c["fy"]
    near,far=0.,np.inf
    for s,o,h in zip(axes,a,radii):
        ray=float(s[0])*u+float(s[1])*v+float(s[2])
        ray=np.where(abs(ray)>1.e-8,ray,np.float32(1.e-8))
        lower=float(-o-h)/ray
        higher=float(-o+h)/ray
        near=np.maximum(near,np.minimum(lower,higher))
        far=np.minimum(far,np.maximum(lower,higher))
    return int(((near<=far)&(near>0.)).sum()),clipped


def err(dims,truth,limit):
    require(isinstance(dims,list) and len(dims)==3 and all(num(v) and v>0 for v in dims),"invalid dimensions")
    delta=[100.*(a/b-1.) for a,b in zip(dims+[math.prod(dims)],truth+[math.prod(truth)])]
    maximum=max(map(abs,delta))
    require(num(maximum),"invalid score")
    return dict(delta=delta,worst=maximum,ok=maximum<limit)


def check_method(output,score,pixels,m):
    require(hashed(output["q"]) and integer(output["valid"]) and 0<=output["valid"]<=640*480,"raster")
    n,hit,mae,bias=(score[k] for k in ("n","hits","mae","signed"))
    require(integer(n) and integer(hit) and 0<=hit<=n<=min(pixels,output["valid"]),"support")
    if n:
        require(num(mae) and num(bias) and abs(bias)<=mae+1.e-8 and
                .25*(n-hit)<=mae*n+1.e-8 and mae<96.,"invalid depth residual")
    else:require(mae is None and bias is None,"absent residual")
    fit=output["fit"]
    require(set(fit)<={"initial","released","reason"} and
            ("released" in fit)==("reason" not in fit) and
            ("released" not in fit or "initial" in fit),"invalid acceptance")
    z=m["z"]
    d=dict(n=n,valid=output["valid"],bias=bias,mae=mae,hits=hit,yield025=hit/pixels,coverage=n/pixels)
    if "reason" in fit:
        require(isinstance(fit["reason"],str) and fit["reason"],"empty reason")
        d.update(reason=fit["reason"])
    for key in ("initial","released"):
        if key in fit:d[key]=err(fit[key],m["dims"],LIMITS[z])
    return d


def review(zone,i,rec,item,visibility):
    m=item["design"]
    n,clipped=visibility
    require(rec["id"]==i and rec["cropped"] is clipped and rec["pixels"]==n and n>0,"changed pose or visibility")
    out=rec["output"]
    require(rec["seal"]==sha(encode(out)) and all(hashed(out[k]) for k in ("input","q","conf")),"changed output")
    motion=out["motion"]
    methods=out["methods"]
    if isinstance(motion,str):
        require(motion in ("local_motion","global_motion","exposure_step") and rec["change"] is None,"invalid veto")
        expect={"last","pre"}
    else:
        require(isinstance(motion,list) and len(motion)==2 and all(num(v) for v in motion)
                and 0<=motion[0]<=.35 and 0<=motion[1]<=6.,"motion")
        expect=set(METHODS)
    require(set(methods)==set(rec["scores"])==expect,"partial result")
    data={k:check_method(v,rec["scores"][k],n,m) for k,v in methods.items()}
    if "central" in data:
        a,b=data["upper"],data["central"]
        require(a["n"]==b["n"] and a["valid"]==b["valid"],"changed support count")
        lo,eq,hi,total=rec["change"]
        require(all(map(integer,rec["change"])) and min(lo,eq,hi)>=0 and
                lo+eq+hi==a["n"] and hi-16*lo<=total<=16*hi-lo,"changed vote counts")
        expected=0. if not a["n"] else (b["bias"]-a["bias"])*64*a["n"]
        require(abs(total-expected)<1.e-4,"changed bias")
        require(not (lo+hi) or methods["upper"]["q"]!=methods["central"]["q"],"changed samples")
    return dict(key=zone+"/"+str(i),z=m["z"],finish=item["finish"],pitch=m["pitch"],pose=m["seed"],
                pixels=n,cropped=clipped,methods=data,change=rec["change"],input=out["input"],seal=rec["seal"],
                motion=motion)


def load(zone,path):
    body=path.read_bytes()
    doc=json.loads(body)
    require(encode(doc)==body,"noncanonical report")
    setup=doc["setup"]
    require(setup["job"]==check_files(zone) and setup["mode"]=="TRAIN" and setup["physical"] is False and
            setup["n"]==len(doc["rows"])==80 and
            [setup[k] for k in ("numpy","scipy","cv2","numba")]==["1.26.4","1.13.1","4.10.0","0.60.0"],"unexpected run")
    rows=[]
    cache={}
    for i,(rec,item) in enumerate(zip(doc["rows"],plans(zone),strict=True)):
        key=item["design"]["seed"]
        if key not in cache:cache[key]=count_face(item["design"])
        rows.append(review(zone,i,rec,item,cache[key]))
    require(len({r["input"] for r in rows})==80 and len(cache)==40,"duplicate exposures")
    return rows,dict(file=path.resolve().relative_to(ROOT).as_posix(),sha=sha(body),archive=JOBS[zone],setup=setup)

def stats(values):
    seq=sorted(v for v in values if v is not None)
    if not seq:return None
    return dict(n=len(seq),p50=statistics.median(seq),p90=seq[math.ceil(.9*len(seq))-1],
                mean=math.fsum(seq)/len(seq))


def group(rows):
    result=dict(n=len(rows),clipped=sum(a["cropped"] for a in rows),
                veto=sum(isinstance(a["motion"],str) for a in rows),methods={})
    for key in METHODS:
        counts=Counter()
        seq=[]
        for r in rows:
            rec=r["methods"].get(key)
            if rec is None:counts[r["motion"]]+=1
            else:
                seq.append(rec)
                if "reason" in rec:counts[rec["reason"]]+=1
        d={metric:stats(v[metric] for v in seq) for metric in ("mae","bias","coverage","yield025","valid")}
        d.update(reasons=dict(counts),n=len(seq),support=sum(v["n"] for v in seq),
                 hit025=sum(v["hits"] for v in seq),pixels=sum(v["pixels"] for v in rows))
        d["box_rate"]=sum(v["yield025"] for v in seq)/len(rows)
        for what in ("initial","released"):
            values=[(r["key"],r["methods"][key][what]) for r in rows if what in r["methods"].get(key,{})]
            fails=[k for k,v in values if not v["ok"]]
            d[what]=dict(ok=len(values)-len(fails),bad=len(fails),reject=len(rows)-len(values),fails=fails,
                       worst=stats(v["worst"] for k,v in values),
                       axes=[stats(abs(v["delta"][i]) for k,v in values) for i in range(4)])
        require(sum(counts.values())==d["released"]["reject"],"rejection accounting")
        result["methods"][key]=d
    pairs=[r for r in rows if r["change"] is not None]
    result["change"]=[sum(r["change"][i] for r in pairs) for i in range(4)]
    changes={}
    for key in ("central","last","pre"):
        a,b="upper",key
        sub=[(r["methods"][a],r["methods"][b]) for r in pairs]
        both=[(v,w) for v,w in sub if v["n"] and w["n"]]
        out=dict(n=len(both),net_hits=sum(w["hits"]-v["hits"] for v,w in sub),
                 mae_change=stats(w["mae"]-v["mae"] for v,w in both),
                 bias_change=stats(w["bias"]-v["bias"] for v,w in both),
                 improved=sum(w["mae"]<v["mae"] for v,w in both),
                 worse=sum(w["mae"]>v["mae"] for v,w in both))
        for stage in ("initial","released"):
            ok=lambda item:bool(item.get(stage,{}).get("ok"))
            good=[(v[stage],w[stage]) for v,w in sub if stage in v and stage in w]
            out[stage]=dict(gained=sum(ok(w) and not ok(v) for v,w in sub),
                             lost=sum(ok(v) and not ok(w) for v,w in sub),
                             matched=len(good),worst_change=stats(w["worst"]-v["worst"] for v,w in good))
        changes[key]=out
    result["versus_upper"]=changes
    return result


def calculate():
    files={}
    rows=[]
    for zone in JOBS:
        extra,files[zone]=load(zone,PATHS[zone])
        rows.extend(extra)
    require(len(set(r["input"] for r in rows))==160,"reused inputs")
    groups={"all":group(rows)}
    for z in LIMITS:
        bucket=[r for r in rows if r["z"]==z]
        require(Counter(r["finish"] for r in bucket)=={"white":20,"carton":20},"split error")
        groups[str(z)]=group(bucket)
        for material in ("white","carton"):
            groups[str(z)+"."+material]=group([r for r in bucket if r["finish"]==material])
    for material in ("white","carton"):groups[material]=group([r for r in rows if r["finish"]==material])
    for pitch in (17.,37.):groups[str(pitch)]=group([r for r in rows if r["pitch"]==pitch])
    return dict(format="static-order-1",source={p.name:sha(p.read_bytes()) for p in
                     (Path(__file__),Path(__file__).with_name("temporal_exchange.py"))},
                inputs=files,mode="TRAIN",physical=False,includes_station_motion=False,groups=groups,rows=rows)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--check",type=Path)
    args=parser.parse_args()
    result=calculate()
    raw=encode(result)
    target=args.check or DEST
    if not args.check and not target.exists():
        with target.open("xb") as f:f.write(raw)
    require(raw==target.read_bytes(),"changed report")
    for name in ("all","500","1000","2000","3000","carton","white"):
        g=result["groups"][name]
        print(name,g["n"],"motion veto",g["veto"])
        for kind,d in g["methods"].items():
            def fmt(k):
                t=d[k]
                return "%d/%d/%d"%(t["ok"],t["bad"],t["reject"])
            print("%-8s coverage %.2f%% MAE %.5f bias %.5f hits %.2f%% numeric %s fit %s"%(
                kind,100*d["coverage"]["p50"],d["mae"]["p50"],d["bias"]["p50"],100*d["box_rate"],
                fmt("initial"),fmt("released")))
    print("PASS 160 TRAIN, all inputs bound, no field or deployment claim",target,sha(raw))


if __name__=="__main__":main()

