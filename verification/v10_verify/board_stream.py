"""Verilator replay of the timing candidate, excluding only initialized peripherals.

The GBE timing snapshot is the source, not a reduced packet model. Boot paths
are local to the simulation. The capture stimulus, assertions and packet
decoder are unchanged from the previously executed OSC9 local regression.
"""
from board_stage import Path,ROOT,sha,read,write,receipt,job,need,sys,json,re
from datetime import datetime
V9=ROOT/"verification/v9_verify"
sys.path.insert(1,str(V9))
from osc9_worker import local_live as worker
from live_fixtures import vector,stimulus,harness,ports
from cloud_live import TOP
OUT=ROOT/"board_test_kit/results_v10"
SIM=ROOT/".sim_out/v10"
REF=ROOT/"verification/board_test_kit/results_v9/live_sim_20261220_175212_115.json"
OMIT=("io_clocks_v8.v","ov5640_dual_init_sync.v","phy_v8.v","vts_servo_fine_v9.v")
BATCHES=(("identity",False),("synthetic",True))

def contents(d):
    m=receipt(d)
    src=d/"src"
    rtl={"src/"+p.name:p.read_bytes() for p in src.glob("*.v") if p.name not in OMIT}
    need(len(rtl)==43 and "src/contest_queue_v10.v" in rtl and "src/contest_view_v10.v" in rtl,"missing RTL")
    for label,warp in BATCHES:
        h,grid=vector(warp)
        if not warp:
            need(h.splitlines()[:-1]==read(src/"depth_profile.vh").splitlines()[:-1]
                 and grid.splitlines()==read(src/"grid_boot.hex").splitlines(),"profile disagreement")
        files={"depth_profile.vh":h.encode(),"grid_boot.hex":grid.encode(),"input.bin":stimulus(warp),
               TOP+".sv":ports(read(V9/(TOP+".sv"))).encode(),
               "main.cpp":harness(read(V9/"sim_contest_stream_v9.cpp"),warp).encode()}
        rtl.update({label+"/"+k:v for k,v in files.items()})
    scripts=[Path(__file__),Path(worker.HERE),V9/"sim_contest_stream_v9.cpp",V9/(TOP+".sv")]
    scripts.extend(V9/(s+".py") for s in ("cloud_live","cloud_contest","live_fixtures","dot_worker"))
    need(sha(REF)=="b1d0c00915a6e05ed20dab390929ce80367a4db1d29078049683fbca7b7076fe","v9 changed")
    return rtl,dict(board=m["run"],manifest=sha(d/"source.json"),excluded=list(OMIT),reference=sha(REF),
                    tools={a.name:sha(a) for a in scripts})

def validate(path,board,stage=False):
    files,config=contents(board)
    hashes={}
    for rel,b in files.items():
        p=path/rel
        if stage:
            p.parent.mkdir(exist_ok=True,parents=True)
            write(p,b)
        need(p.read_bytes()==b,"snapshot changed "+rel)
        hashes[rel]=sha(p)
    need(set(t.name for t in (path/"src").iterdir())=={Path(s).name for s in files if s.startswith("src/")},
         "extra source")
    meta=dict(config=config,sources=hashes)
    if stage:write(path/"hashes.json",json.dumps(meta,sort_keys=True,indent=2).encode())
    need(meta==json.loads((path/"hashes.json").read_bytes()),"inconsistent input manifest")

def check(path,board,verify):
    validate(path,board)
    ref=json.loads(REF.read_bytes())
    need(ref["passed"],"incomplete reference")
    result=dict(name=path.name,manifest=sha(path/"hashes.json"),board=board.name,
                simulated_only=True,field_verified=False,batches={})
    for label,warp in BATCHES:
        t=worker.batch(path,label,warp,verify)
        result["batches"][label]=t
        for name,item in t["cases"].items():
            orig=ref["tests"][label]["cases"][name]
            need(item.get("exit")==0 and "failure" not in item,"failed "+name)
            for k in ("wire_hash","frames","counts","fields"):
                need(json.loads(json.dumps(item.get(k)))==orig.get(k),
                     "changed "+name+" "+k)
    worker.compare(dict(tests=result["batches"]))
    validate(path,board)
    result["passed"]=True
    report=OUT/(path.name+".json")
    raw=json.dumps(result,indent=2,allow_nan=False).encode()
    if not verify:
        OUT.mkdir(exist_ok=True,parents=True)
        write(report,raw)
    need(raw==report.read_bytes(),"changed output receipt")
    print("PASS replay" if verify else "PASS live logic",report,sha(report),flush=True)
if __name__=="__main__":
    base=job(sys.argv[1])
    if len(sys.argv)==2:
        path=SIM/("stream_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        path.mkdir(exist_ok=False)
        print(path,flush=True)
        validate(path,base,True)
        check(path,base,False)
    else:
        need(len(sys.argv)==3 and re.fullmatch(r"stream_\d{8}_\d{6}_\d{6}",sys.argv[2]),"invalid replay")
        path=SIM/sys.argv[2]
    check(path,base,True)
