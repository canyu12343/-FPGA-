"""VGA integration gate. A different profile from both previous cameras.
The signed receipts store no raw captures. The prior grid has to pass its own
STA check before programming. Only a simulation proof may start place/route.
"""
from component_board_v10 import (check,path,read,sha,need,encode,write,ARCHIVE,HERE,ROOT,
                           os,re,sys,struct,zlib,Path,json,contextlib,io)
from board_report import validate
from check_queue_sync import verify as queue
from component_sim_v10 import check as engine_check
from region_wire_test import test as pin_test
from row_gate_v10 import raw_packet_test
from frontier_eval_v10 import verify as standalone

def fixtures(cfg):
    f=ARCHIVE/"frontier_small_20261221_185941_670016.json"
    s=json.loads(f.read_bytes())
    need(s["bench"]==sha(HERE/"tb_frontier_v10.sv") and s["controller"]==sha(HERE/"test_frontier_v10.py")
         and s["rtl"]==cfg["inputs"]["frontier_ccl_v10.v"]
         and sum(t["frames"] for t in s["tests"])==8992 and sum(t["components"] for t in s["tests"])==25552,
         "short exhaustive suite")
    proof={f.name:sha(f)}
    for stamp in ("190707_236995","190728_632430","190849_549847"):
        f=ARCHIVE/("frontier_exact_20261221_"+stamp+".json")
        t=json.loads(f.read_bytes())
        w,h,_,p,sources=standalone(t["engine"])
        need(t["entry"]==sha(HERE/"frontier_eval_v10.py") and t["oracle"]==s["controller"] and
             t["sources"]==sources and t["binary"]==sha(p) and
             (t["width"],t["height"])==(w,h) and t["synthetic"] and not t["private"] and
             all(cfg["inputs"][name]==sources[name] for name in ("frontier_ccl_v10.v","frontier_locator_v10.v"))
             and len(t["frames"])==(204 if w==37 else 17) and t["frames"][0]["components"]==(w*h+1)//2
             and all(r["passed"] and r["latency"]<=w+1240 for r in t["frames"]),"locator suite")
        proof[f.name]=sha(f)
    return proof

def preflight(local,name,sim,generate=False):
    d=path(name)
    cfg=check(d,local)
    need(re.fullmatch(r"component_engine_\d{8}_\d{6}_\d{6}\.json",sim),"proof name")
    f=ARCHIVE/sim
    proof=json.loads(f.read_bytes())
    model=engine_check(proof,proof["name"])
    need(model["parent"]==name and model["manifest"]==sha(d/"component.json")
         and model["grid"]==cfg["grid"],"wrong simulated build")
    wire=raw_packet_test(d,cfg,generate)
    pins=pin_test(d,cfg,not (d/'region_pin.log').exists() and generate)
    small=fixtures(cfg)
    rec=dict(image=name,epoch=cfg["grid"]["epoch"],wire_proof=wire,region_proof=pins,fixtures=small,sim=sim,sim_hash=sha(f),
             source=sha(d/"component.json"),auditor=sha(Path(__file__)),metric=False)
    p=d/"component_preflight.json"
    if generate:write(p,encode(json.dumps(rec,indent=2,sort_keys=True)))
    need(json.loads(p.read_bytes())==rec,"missing connection proof")
    return cfg

def ready(local,name):
    d=path(name)
    p=d/"component_preflight.json"
    return preflight(local,name,json.loads(p.read_bytes())["sim"])

def report(local,name):
    d=path(name)
    cfg=ready(local,name)
    log=read(d/"build.log")
    need("DONE "+name in read(d/"status.log") and "GBE_V9_COMPLETE" in log
         and not re.search(r"^E:|Adm-4096",log,re.M),"unfinished route")
    sta=validate(d,reference=True)
    with contextlib.redirect_stdout(io.StringIO()):queue(name)
    sta.update(queue_sync_verified=24,reference=False)
    need(sta["seed"]==cfg["seed"] and len(sta["clocks"])==5,"wrong run")
    bit=d/"prj_tasks/pnr_1/generate_bitstream/contest_board_v9.sbit"
    need(bit.resolve()==bit and bit.stat().st_size>10000,"file")
    return dict(run=name,sta=sta,pass_internal=sta["internal_pass"],external_pass=None,
                field_verified=False,mode=cfg["profile"],metric=False,private=True,port=52010,
                file=bit.as_posix(),sha=sha(bit),sources=sha(d/"component.json"),auditor=sha(Path(__file__)),
                epoch=cfg["grid"]["epoch"],grid=cfg["grid"]["grid"],
                preflight=sha(d/"component_preflight.json"))

def confirm_parent(local,name):
    from row_gate_v10 import report as parent_report,confirm_parent as ancestors
    p=json.loads((path(name)/"component.json").read_bytes())["parent"]
    row=parent_report(local,p)
    need(row==json.loads((ARCHIVE/"timing"/(p+".json")).read_bytes()) and row["pass_internal"]
         and row["mode"]=="row_diagnostic","parent failed qualification")
    ancestors(local,p)

if __name__=="__main__":
    local,name=sys.argv[1:3]
    if sys.argv[3:]==["--check"]:
        print("VERIFIED",ready(local,name)["name"])
    elif len(sys.argv)==5 and sys.argv[3]=="--bind":
        print("SIMULATION VERIFIED",preflight(local,name,sys.argv[4],True)["name"])
    else:
        need(sys.argv[3:] in ([],["--save"]),"arguments")
        result=report(local,name)
        out=ARCHIVE/"timing"/(name+".json")
        b=(json.dumps(result,indent=2,sort_keys=True)+"\n").encode()
        if "--save" in sys.argv and not out.exists():write(out,b)
        need(out.read_bytes()==b,"changed timing")
        if "--save" in sys.argv or not result["pass_internal"]:
            a=result["sta"]
            print(name,a["gates"],a["resources"],{k:v["wns"] for k,v in a["clocks"].items()})
        else:
            confirm_parent(local,name)
            print(json.dumps({k:v for k,v in result.items() if k!="sta"}))
        need(result["pass_internal"],"STA, budget or pin checks failed")
