"""Compare only routed PDS II=1 reports, with dependency, cell and route checks."""
from pathlib import Path
import sys, csv, hashlib, json, re
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"verification/v9_verify"))
from timing import scan,sha,require,read
BASE=ROOT/".sim_out/pds_v10"
OUT=ROOT/"board_test_kit/results_v10/timing"

def inputs(directory):
    path=directory/"src"
    actual={}
    with (directory/"sources.csv").open(encoding="utf-8-sig",newline="") as f:
        for row in csv.DictReader(f):
            p=Path(row["Path"]).resolve()
            require(p.is_relative_to(path) and sha(p)==row["Hash"].lower(),"changed source")
            actual[p.relative_to(path).as_posix()]=sha(p)
    tcl=read(path/"build_v7.tcl")
    # Keep the exact relative design identifiers. Exclude output paths only.
    used={p:val for p,val in actual.items() if path.as_posix()+"/"+p in tcl}
    for name in ("sgm_feedback_v6","remap_bilinear","stereo_vision_top","sgm_5path_wta_fused","grid_commit_v9"):
        require(any(p.endswith("/"+name+".v") for p in used),"missing "+name)
    require("production_config_v7.json" in actual,"no config")
    for p in ("production_config_v7.json","production_config.tcl"):
        used[p]=actual[p]
    used["build_normalized"]=hashlib.sha256(tcl.replace(path.as_posix(),"$SOURCE").encode()).hexdigest()
    return used

def critical(rtr):
    rows=[]
    items=re.split(r"(?=^Startpoint\s*:)",rtr,flags=re.M)[1:]
    for s in items:
        if not re.search(r"^Path Type\s*:\s*max \(slow corner\)",s,re.M):continue
        ab=re.findall(r"^(?:Startpoint|Endpoint)\s*:\s*(\S+)",s,re.M)
        head=s.split("Data arrival time",1)[0]
        # Exclude the clock network. Include both logic and routing delay.
        data=re.split(r"\btco\s+",head,maxsplit=1)[-1]
        wire=re.findall(r"net\s+\(fanout=(\d+)\)\s+([\d.]+)\s+[\d.]+\s+([^\r\n]+)",data)
        wire=sorted(((float(t),int(n),w.strip()) for n,t,w in wire),reverse=True)
        breakdown=re.search(r"Logic:\s*([\d.]+)ns\(([\d.]+)%\), Route:\s*([\d.]+)ns\(([\d.]+)%\)",s)
        slack=re.search(r"Slack\s*\(\w+\)\s*([-+.\d]+)",s)
        levels=re.search(r"Logic Levels:\s*(\d+)",s)
        require(len(ab)==2 and breakdown and levels and slack,"path format")
        r=dict(start=ab[0],end=ab[1],slack=float(slack[1]),levels=int(levels[1]),
               logic_ns=float(breakdown[1]),route_ns=float(breakdown[3]),route_pct=float(breakdown[4]),
               longest_nets=wire[:3])
        rows.append(r)
    require(rows,"no slow paths")
    return rows

def report(run,seed):
    require(re.fullmatch(r"\d{8}_\d{6}_\d{3}",run),"run id")
    d=BASE/run
    meta=json.loads((d/"strategy.json").read_bytes())
    r=scan(d,seed)
    used=inputs(d)
    rtl=read(d/"src/fpga_core/sgm_feedback_v6.v")
    tree={"octet":"octet_v9","winner":"winner_v10","quartet":"cache_v9","thermo":"thermo_v9"}
    require("sgm_min_"+tree[meta["design"]]+" aux" in rtl and "parameter MIN_CACHE = 1" in rtl,
            "wrong feedback")
    require(("store_enable" in read(d/"src/fpga_core/remap_bilinear.v"))==bool(meta.get("remap_store")),
            "wrong memory implementation")
    require(meta["run"]==run and seed in meta["seeds"] and meta["period_ps"]==round(r["period_ns"]*1000)
            and f"-fanout_guide {meta['fanout']}" in read(d/"src/build_v7.tcl"),"strategy mismatch")
    f=next(d.glob(f"720p96_ii1_v7_s{seed}_*ns/prj_tasks/pnr_1/report_timing/v6_top_inst.rtr"))
    trace=critical(read(f))
    require(abs(trace[0]["slack"]-r["checks"]["Slow Setup"]["slack"])<=.001,"worst path mismatch")
    return dict(r,core_only=True,board=False,strategy=meta,slow_paths=trace,inputs=used,
                tool_sha256=sha(Path(__file__)),parser_sha256=sha(ROOT/"verification/v9_verify/timing.py"))
def save(r):
    OUT.mkdir(exist_ok=True,parents=True)
    p=OUT/(r["strategy"]["run"]+"_s"+str(r["seed"])+".json")
    body=json.dumps(r,sort_keys=True,indent=2).encode()+b"\n"
    if p.exists():require(body==p.read_bytes(),"conflicting evidence")
    else:
        with p.open("xb") as f:f.write(body)
    return p
if __name__=="__main__":
    r=report(sys.argv[1],int(sys.argv[2]))
    print(r["passed"],r["fmax_mhz"],r["checks"]["Slow Setup"],r["checks"]["Fast Hold"],r["util"])
    for row in r["slow_paths"]:
        print(row["slack"],row["levels"],row["route_pct"],row["start"][-85:],row["end"][-76:])
    if "--save" in sys.argv:print(save(r))
