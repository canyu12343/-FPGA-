"""Strictly separate the previous-exposure experiment from its TRAIN scoring."""
from next_exposure import (Path,sys,ROOT,OUT,SIM,sha,np,store,get,require,path,N,FIX,ORIGINAL,
                          approved,validate,json)
from rtl_replay_check import pixels,frame,GRID,counters,WH
from tile_replay import labels
from geometry_v10.tile_gate import evidence,configure,proposals
from geometry_v10.tile_confirmation import confirm_hints
from geometry_v10.fast_location import locate
from contest_record_v9 import dump
from udp_contest_v9 import reliable

def signatures():
    paths=[Path(__file__),Path(__file__).with_name("next_exposure.py"),Path(__file__).with_name("tile_replay.py"),
          Path(__file__).with_name("rtl_replay_check.py")]
    paths+=list((ROOT/"software/host_pc").glob("*.py"))
    paths+=[ROOT/"software/host_pc/geometry_v10"/(s+".py") for s in
            ("fast_location","local_preview","rim_preview","tile_gate","tile_confirmation","plane_commands")]
    return {s.relative_to(ROOT).as_posix():sha(s) for s in paths}

def decode(row,d,lines,cmd,cam):
    j=row["j"]
    old=cmd["cfg"]
    raw=[counters(b) for b in lines[4*j-3:4*j+1]]
    hint,loc,stat,credit=[next(x for x in raw if k in x) for k in ("hint","locator","frame","credit")]
    require(j==hint["hint"]==credit["credit"]==cmd["frame"] and
            credit['cycles']==stat['cycles']==942167 and credit['hint_time']==hint['time'] and
            WH<min(credit["legacy_time"],hint["time"])<=max(credit["legacy_time"],hint["time"])<=stat['cycles'],
            "token/credit")
    src=d/f"lr_{j:03d}.bin"
    receipt=frame(d,dict(frame=j,sha=sha(src)),loc,stat)
    blob=(d/f"depth_{j:03d}.bin").read_bytes()
    l,r,q,c,_=pixels(blob)
    data=evidence(l,q,c,old)
    count,wins=labels(data["mask"])
    require(hint['flags']==0 and count<=255 and int(data["mask"].sum())==hint["tiles"],"invalid hints")
    n=hint["mask"].bit_count()
    hs=[tuple(hint[f"{a}{i}"] for a in ("x","y","X","Y","n")) for i in range(4)]
    require(hint["mask"]==(1<<n)-1 and not any(any(w) for w in hs[n:]) and
            [w[-1] for w in wins[:4]]==[w[-1] for w in hs[:n]] and
            set(hs[:n])<=set(wins) and len(set(hs[:n]))==n,"boundaries or areas")
    proposal=[dict(box=list(w[:4]),tiles=w[4]) for w in hs[:n]]
    result=confirm_hints(l,r,q,c,cam,old,proposal)
    try:
        fresh=configure(l,q,c,cam)
        ref=proposals(evidence(l,q,c,fresh))
        control=confirm_hints(l,r,q,c,cam,fresh,ref)
    except (ValueError,np.linalg.LinAlgError) as exc:
        ref=[]
        control=dict(found=False,reason=str(exc))
    fast=locate(l,r,q,c,cam)
    previous=(SIM/ORIGINAL/f"depth_{j:03d}.bin").read_bytes()
    l0,r0,q0,c0,_=pixels(previous)
    use=reliable(q,c)&reliable(q0,c0)
    difference=q[use].astype("i")-q0[use]
    return dict(key=row['name'],j=j,first=row["previous"],raw=sha(src),dep=receipt["sha"],
                command=row["cmd"],labels=count,credits=credit,legacy=loc,cycles=stat["cycles"],stat=stat,
                counts=dict(valid_both=int(use.sum()),unequal=int(np.count_nonzero(difference)),
                            over_quarter=int((abs(difference)>16).sum())),
                windows=proposal,static_reference=ref,causal=result,control=control,fast=fast)

def predict(d,limit):
    stamps=signatures()
    m=get(d/"manifest.json")
    require(m==approved(),"input changed")
    validate(d,m)
    lines=(d/"run.log").read_text(encoding="utf-8-sig").splitlines()
    require(lines[0]==GRID and len(lines)>=4*limit+1 and (limit!=N or len(lines)==4*N+1),"log length")
    items=get(SIM/FIX/"commands.json")["items"]
    info=get(SIM/ORIGINAL/"index.json")["rows"]
    rows=[]
    for k,r in enumerate(m["rows"][:limit]):
        a=decode(r,d,lines,items[k],info[k]["cam"])
        rows.append(json.loads(dump(a)))
        if len(rows)%20==0:print("verified",len(rows),flush=True)
    require(stamps==signatures(),"source drift")
    if limit==N:
        return dict(manifest=sha(d/"manifest.json"),log=sha(d/"run.log"),sources=stamps,
                    rows=rows,train_only=True,physical=False,calibrated=False)
    print("SMOKE",len(rows),"prior commands, no scoring")

def evaluate(d):
    p=d/"predictions.json"
    x=get(p)
    require(x["sources"]==signatures() and len(x["rows"])==N and x["manifest"]==sha(d/"manifest.json") and
            x["log"]==sha(d/"run.log") and x["train_only"] and not x["physical"],"unsealed prediction")
    sys.path.insert(0,str(Path(__file__).resolve().parent))
    from bundle_score import truth
    from camera_eval import reference,location
    gt={k:(z,m) for k,z,_,m in truth("matrix") if z>=2000}
    require(set(gt)=={r['key'] for r in x['rows']} and len(gt)==N,"roster")
    rows=[]
    for r in x["rows"]:
        z,meta=gt[r['key']]
        ref,bb=reference(meta)[-2:]
        def match(value):
            return location(dict(found=value["found"],reason=value.get("reason"),**value.get("position",{})),ref,bb)
        def check(w):
            return any(location(dict(found=True,box=u["box"],xyz_mm=[0.,0.,0.]),ref,bb)["localized"] for u in w)
        row=dict(key=r["key"],z=z,hint=check(r['windows']),static_hint=check(r['static_reference']),
                 labels=r['labels'],ccl_error=r['legacy']['error'],counts=r['counts'])
        for method in ("causal","control","fast"):row[method]=match(r[method])
        rows.append(row)
    sums={}
    for dist in ("all",2000,3000):
        group=[r for r in rows if dist in ("all",r["z"])]
        st=dict(n=len(group),matched=sum(g["hint"] for g in group),
                same_frame_reference=sum(g["static_hint"] for g in group),
                lost_relative=sum(g["static_hint"] and not g["hint"] for g in group),
                recovered_relative=sum(g["hint"] and not g["static_hint"] for g in group),
                peak_labels=max(r["labels"] for r in group),ccl_errors=sum(bool(r["ccl_error"]) for r in group))
        for method in ("causal","control","fast"):
            ok=[r[method]['surface_mm'] for r in group if r[method]['localized']]
            st[method]=dict(confirmed=len(ok),within10=sum(z<=10 for z in ok),
                         wrong=sum(r[method]['found'] for r in group)-len(ok),
                         errors_mm=np.quantile(ok,[.5,.9]).tolist() if ok else None)
        sums[str(dist)]=st
        print(dist,st,flush=True)
    print(store(OUT/(d.name+".json"),dict(summary=sums,train_only=True,physical=False,source=sha(p),
         checker=sha(Path(__file__)),rows=rows),True))
if __name__=="__main__":
    d=path(sys.argv[1])
    if len(sys.argv)==3 and sys.argv[2]=="--smoke":predict(d,1)
    elif len(sys.argv)==3 and sys.argv[2]=="--score":evaluate(d)
    else:print(store(d/"predictions.json",predict(d,N),True),flush=True)
