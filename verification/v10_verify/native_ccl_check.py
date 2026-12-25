"""Account independently for the difference between CCL done and a usable ROI.

Run unchanged plane+CCL twice from the exact replayed Q6/flags. Match every
native metadata field before interpreting any internal error bit. The second
plane is an optimistic two-pass static experiment, not a streaming input.
"""
from train_io import ROOT,SIM,OUT,stamp,store,require,get,sha,Path,sys,np
sys.path.insert(0,str(Path(__file__).resolve().parent))
from rtl_replay_check import counters,checked_run,check,pixels
from geometry_v10.plane_commands import preflight,plane_q6
from collections import Counter
import csv,subprocess,re,hashlib

def build(name):
    require(re.fullmatch(r'locator_\d{8}_\d{6}_\d{3}',name),"target")
    d=SIM/name
    require((d/"status.txt").read_text().strip()=="PASS" and
            (not (d/"flags.txt").exists() or not (d/"flags.txt").read_text().strip()),"incomplete build or flags")
    sources={}
    for kind in ("inputs","binary"):
        with (d/(kind+".csv")).open(encoding="utf-8-sig",newline="") as f:
            for row in csv.DictReader(f):
                f0=Path(row['Path'])
                require(f0.resolve().is_relative_to(d.resolve()) and sha(f0)==row["Hash"].lower(),"changed input")
                if f0.name!="run.exe":
                    src=ROOT/'hardware/fpga_core'/f0.name if f0.suffix==".v" and not f0.name.startswith("tb_") else Path(__file__).with_name(f0.name)
                    require(sha(src)==sha(f0),"stale source")
                sources[f0.name]=sha(f0)
    require(set(sources)=={'run.exe','build_locator.ps1','tb_locator_v10.v','sim_locator_v10.cpp',
                          'plane_gate_v5.v','ccl_3d_locator.v'},"unexpected simulator")
    return d,sources

def replay(name,paired):
    d,sigs=build(name)
    p=checked_run(paired)
    check(p)
    idx=get(p/"index.json")
    pin=OUT/(paired+".json")
    receipt=get(pin)
    for n in ("ccl_3d_locator.v","plane_gate_v5.v"):
        require(sigs[n]==idx["rtl"]["fpga_core/"+n],"not the same RTL")
    here=SIM/("native_ccl_"+stamp())
    here.mkdir()
    print(here,flush=True)
    plan=[]
    registry={}
    rows={}
    for rec in receipt["samples"]:
        j=rec["seq"]
        f=p/f"depth_{j:03d}.bin"
        b=f.read_bytes()
        require(rec["sha"]==hashlib.sha256(b).hexdigest(),"corrupt capture")
        l,r,q,c,_=pixels(b)
        src=idx["rows"][j-1]
        cam=src["cam"] if j<=80 else idx["rows"][src.get("original",1)-1]["cam"]
        tests=dict(fixed=dict(a=0,b=0,c=512<<16,margin=64))
        row=dict(seq=j,source=rec["sha"],key=src.get("key"))
        rows[str(j)]=row
        try:
            cfg=preflight(q,c,cam)
            tests["same_frame"]={k:cfg[k] for k in tests["fixed"]}
        except (ValueError,np.linalg.LinAlgError) as exc:
            row["no_plane"]=str(exc) or "unsupported"
        for kind,cfg in tests.items():
            ident=j*10+int(kind=="same_frame")
            mask=((q<=6144)&(q>=plane_q6(cfg,q.shape)+cfg["margin"])).astype('u1')
            h=here/f"mask_{ident}.bin"
            h.write_bytes(mask.tobytes())
            a,b,c,m=[int(cfg[key]) for key in ("a","b","c","margin")]
            plan.append(f"{ident} {f.as_posix()} {h.as_posix()} 0 {a} {b} {c} {m} 128 0")
            registry[ident]=kind,int(mask.sum()),sha(h),cfg
    mf=here/'plan.txt'
    mf.write_text('\n'.join(plan)+'\n')
    with (here/"run.log").open("xb") as out:
        subprocess.run([str(d/"run.exe"),str(mf)],stdout=out,check=True)
    for line in (here/"run.log").read_text().splitlines():
        u=counters(line)
        j=u["id"]//10
        kind,hits,mhash,cfg=registry.pop(u["id"])
        require(u["foreground"]==hits,"wrong foreground")
        if kind=="fixed":
            expected=receipt["samples"][j-1]["locator"]
            require(expected["locator"]==j and all(u[k]==v for k,v in expected.items() if k!="locator"),
                    f"metadata mismatch at {j}")
        rows[str(j)][kind]=dict(values=u,mask=mhash,command=cfg)
    require(not registry and len(rows)==84 and sigs==build(name)[1],"incomplete or changed")
    for a,b in ((83,1),(84,80)):
        require(rows[str(a)]["source"]==rows[str(b)]["source"],"non-repeating input")
        for k in ("fixed","same_frame"):
            require(dict(rows[str(a)][k]["values"],id=0)==dict(rows[str(b)][k]["values"],id=0),"non-repeating metadata")
    sources={path.name:sha(path) for path in (Path(__file__),ROOT/"software/host_pc/geometry_v10/plane_commands.py",
                                             ROOT/"software/host_pc/observation_map_v9.py")}
    out=here/"pred.json"
    print("prediction",store(out,dict(train_only=True,physical=False,paired=paired,replay=sha(pin),
                    model=name,build=sigs,code=sources,rows=rows,log=sha(here/"run.log"))),flush=True)
    return out

def report(path):
    # Core verification may prepend the V9 helper directory. Restore the
    # current scorer before importing the two identically named trials.
    here=Path(__file__).resolve().parent
    sys.path.insert(0,str(here))
    import relief_trial
    require(Path(relief_trial.__file__).resolve()==here/"relief_trial.py","wrong scoring revision")
    from bundle_score import truth
    from camera_eval import reference,location
    study=get(path)
    require(study["train_only"] and not study["physical"],"not a train record")
    truthmap={k:m for k,z,_,m in truth("matrix") if z>=2000}
    data=[r for r in study["rows"].values() if r["seq"]<=80]
    require(set(truthmap)=={r["key"] for r in data} and len(data)==80,"coverage")
    score={}
    for key in ("fixed","same_frame"):
        entries=[(r["key"],r[key]["values"]) for r in data if key in r]
        overlap={}
        for k,u in entries:
            if u["valid"] and u["found"]:
                ref,bb=reference(truthmap[k])[-2:]
                loc=location(dict(found=True,box=[u[n] for n in ("x0","y0","x1","y1")],
                               xyz_mm=[u[n] for n in ("X","Y","Z")]),ref,bb)
                overlap[k]=bool(loc["localized"])
        score[key]=dict(n=len(data),configured=len(entries),error_masks=dict(Counter(str(u["flags"]) for _,u in entries)),
                     label_overflow=sum(u["flags"]&1 for _,u in entries),found=len(overlap),matched=sum(overlap.values()),
                     median_fg_px=float(np.median([u["foreground"] for _,u in entries])) if entries else None,
                     peak_labels=max([u["labels"] for _,u in entries],default=0))
    print(score)
    print(store(OUT/(path.parent.name+".json"),dict(src=sha(path),summary=score,study=study),True))
if __name__=='__main__':report(replay(*sys.argv[1:]))
