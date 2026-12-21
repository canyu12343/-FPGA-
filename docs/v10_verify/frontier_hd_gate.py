"""Independent 720p core audit. Three routed seeds, all corners, one pixel ledger.

The old A3 index supplies *only* the manifest and elaboration parameters
needed by implementation(). Runtime evidence is the new signed 84-frame
Verilator comparison against the original six output bytes per pixel.
"""
from region_hd_stage import check,ROOT,BASE,HERE,Path,sha,require,sys,json,re,write
from region_hd_build import folder,verify,OUT,get
from core_certificate import implementation,hash_text
from timing_v10 import report
import contextlib,io

def route(run,seed):
    with contextlib.redirect_stdout(io.StringIO()):meta=check(run)
    require(meta["seeds"]==[seed] and meta["frontier"] and meta["period_ps"]==9500,
            "incorrect placement matrix")
    raw=report(run,seed)
    cert=OUT/f"timing/{run}_s{seed}.json"
    require((json.dumps(raw,sort_keys=True,indent=2)+"\n").encode()==cert.read_bytes(),
            "routed evidence changed")
    recipe,script=implementation(BASE/run,seed,meta,OUT/"A3_20261221_110713_673")
    corners=raw["checks"]
    require(set(corners)=={a+" "+b for a in ("Slow","Fast") for b in
                ("Hold","Setup","Minimum Pulse Width")} and all(c["endpoints"]>0 for c in corners.values()),
            "missing timing coverage")
    ok=raw["passed"] and all(c["violations"]==0 and c["total_slack"]==0 and
                             c["slack"]>=0 for c in corners.values())
    return recipe,dict(name=run,seed=seed,fmax=raw["fmax_mhz"],corners=corners,
        resources=raw["util"],path=raw["slow_paths"][0],implementation=script,
        sources=raw["evidence"],receipt=sha(cert),pass_internal=bool(ok))

def replay(engine,recipe):
    from region_hd_run import audit
    # audit() re-reads the saved data. It cannot invoke PDS, the simulator or a board.
    with contextlib.redirect_stdout(io.StringIO()):
        audit(engine,84)
        bind=verify(engine,False)
    require(len(bind["rtl"])==23 and all(recipe["files"][f]==h for f,h in bind["rtl"].items()),
            "simulation and PDS disagree")
    args={k:int(v) for k,v in re.findall(r"-G([A-Z0-9_]+)=(\d+)"," ".join(bind["params"]))}
    require(args==recipe["configuration"],"simulation parameters")
    p=OUT/(engine+"_84.json")
    proof=get(p)
    require(proof["frames"]==84 and proof["train_only"] and not proof["board"] and
           len(proof["nodes"])==84 and proof["byte_compare"]==464486400,"population")
    require(all(x["seq"]==i and x["cycles"]==942167 and x["locator"]["error"]==0
               for i,x in enumerate(proof["nodes"],1)),"throughput or component error")
    return dict(engine=engine,frames=84,cycles=942167,receipt=sha(p),rtl=bind["rtl"],
           pixel_bytes=proof["byte_compare"],sha=proof["sha"],source=proof["sources"],
           simulator=proof["simulator"],log=proof["log"])

def build(engine,runs):
    require(len(runs)==3 and len(set(runs))==3,"expect three independent placements")
    recipes,tests=zip(*(route(n,i) for i,n in enumerate(runs,1)))
    require(recipes[0]==recipes[1]==recipes[2],"recipe differences across seeds")
    evidence=replay(engine,recipes[0])
    return dict(core_only=True,board=False,metric_verified=False,hardware_fps=None,
        recipe=recipes[0],recipe_sha=hash_text(json.dumps(recipes[0],sort_keys=True)),
        results=tests,replay=evidence,minimum_mhz=min(t["fmax"] for t in tests),
        accepted=all(t["pass_internal"] for t in tests),
        checkers={n:sha(HERE/n) for n in (Path(__file__).name,"timing_v10.py","core_certificate.py",
            "region_hd_stage.py","region_hd_run.py","region_hd_build.py")})

def main(args):
    if len(args)==2:
        r,summary=route(args[0],int(args[1]))
        print(summary["pass_internal"],summary["fmax"],"recipe",hash_text(json.dumps(r,sort_keys=True)))
        return
    x=build(args[0],args[1:])
    p=OUT/"timing"/("frontier_"+x["recipe_sha"][:16]+".json")
    data=(json.dumps(x,indent=2,sort_keys=True)+"\n").encode()
    if not p.exists():write(p,data)
    require(p.read_bytes()==data,"receipt conflict")
    print(p.name,sha(p),x["minimum_mhz"],x["accepted"])
    if not x["accepted"]:raise SystemExit(2)
if __name__=="__main__":main(sys.argv[1:])

