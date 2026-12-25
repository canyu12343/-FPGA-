"""Offline, isolated PG200 build. OSR1 replaces only the final VGA payload path.
Stage, check, or certify. No external communication or programmer call.
"""
from component_board_v10 import (path,ARCHIVE,sha,read,encode,patch,digest,need,write,
    datetime,elaborate,ROOT,HERE,sys,os,Path,contextlib,io,json,re)
from component_gate_v10 import (ready,validate,queue,pin_test,report as old_report,
                            confirm_parent as verify_ancestors)
from row_pack_pins import evaluate,run_dir,QUEUE,pack_queue,pack_mac,MAC
from osr1_mac_v10 import run as mac_verify

def load(p):return json.loads(p.read_bytes())
def parent_check(local,name,full):
    d=path(name)
    p=ARCHIVE/"timing"/(name+".json")
    b=load(p)
    need(b["run"]==name and b["pass_internal"] and b["sources"]==sha(d/"component.json")
         and b["preflight"]==sha(d/"component_preflight.json") and b["mode"]=="component_diagnostic"
         and not b["metric"] and b["private"] and sha(Path(b["file"]))==b["sha"],"unchecked parent")
    if full:
        need(old_report(local,name)==b,"old timing or implementation changed")
        verify_ancestors(local,name)
    return p

def source(local,d,n):
    z=evaluate(n)
    parent=z["name"]
    p=path(parent)
    need(p!=d and p.resolve()==p,"bad parent")
    old=ready(local,parent)
    proof=parent_check(local,parent,False)
    src=p/"src"
    files={f.name:f.read_bytes() for f in src.iterdir()}
    files[QUEUE]=pack_queue(read(src/QUEUE))
    files[MAC]=pack_mac(read(src/MAC))
    need(digest(files[QUEUE])==z["queue"] and digest(files["contest_mac_v9.v"])==z["mac"] and
         all(files[k]==(run_dir(n)/"src"/k).read_bytes() for k in (QUEUE,MAC)),"mac / queue input mismatch")
    files["depth_profile.vh"]=encode(patch(read(src/"depth_profile.vh"),
         (src/"grid_boot.hex").as_posix(),(d/"src/grid_boot.hex").as_posix()))
    s={k:digest(b) for k,b in files.items()}
    need(set(s)==set(old["inputs"]) and {k for k in s if s[k]!=old["inputs"][k]}=={QUEUE,MAC,"depth_profile.vh"}
         and old["grid"]["epoch"]==89,"unexpected board change")
    data=dict(name=d.name,seed=int(d.name[-1]),profile="osr1_diagnostic",wire="OSR1",parent=old["parent"],
       parent_manifest=old["parent_manifest"],grid=old["grid"],receiver=old["receiver"],
       inputs=s,controller=sha(Path(__file__)),preceding=parent,prior=sha(proof),pin_engine=n,
       byte_proof=sha(ARCHIVE/(n+".json")),period_tx=3220,high=6)
    return data,files

def check(local,d,n):
    cfg,files=source(local,d,n)
    need(d.resolve()==d and set(f.name for f in (d/"src").iterdir())==set(files)
       and all((d/"src"/k).read_bytes()==v for k,v in files.items()),"source drift")
    need(not re.search(r"(?i)error|unknown module|dangling|expects|pruning|padding|too (many|few)",read(d/"elab.log")),
         "top connectivity")
    cfg["elab"]=sha(d/"elab.log")
    cfg["mac_reference"]=mac_verify(d,local,cfg["grid"],False)
    return cfg

def preflight(local,d,generate=False):
    cfg=load(d/"osr1.json")
    need(check(local,d,cfg["pin_engine"])==cfg,"unexpected pacing configuration")
    old=path(cfg["preceding"])
    # Check the original engine and its linked CCL/row verification first.
    # The only runtime change is in the tested queue, downstream of the engine.
    base=load(old/"component_preflight.json")
    wire=cfg["mac_reference"]
    region=pin_test(d,cfg,generate)
    summary=dict(image=d.name,origin=cfg["preceding"],parent_records=sha(old/"component_preflight.json"),
           sim=base["sim"],sim_hash=base["sim_hash"],metric=False,wire_proof=wire,region_proof=region,
           expected_queue=cfg["inputs"][QUEUE],cadence_trials=cfg["byte_proof"],
           source=sha(d/"osr1.json"),auditor=sha(Path(__file__)))
    p=d/"osr1_preflight.json"
    if generate:write(p,encode(json.dumps(summary,sort_keys=True,indent=2)))
    need(load(p)==summary,"preflight")
    return cfg

def stage(local,n,seed):
    need(seed in ("1","2","3"),"seed")
    d=path("camera_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+"_s"+seed)
    _,files=source(local,d,n)
    (d/"src").mkdir(parents=True)
    print(d.name,flush=True)
    for k,v in files.items():write(d/"src"/k,v)
    elaborate(d)
    prior=load(path(evaluate(n)["name"])/"component.json")
    mac_verify(d,local,prior["grid"],True)
    cfg=check(local,d,n)
    write(d/"osr1.json",encode(json.dumps(cfg,indent=2,sort_keys=True)))
    preflight(local,d,True)
    print("PASS OSR1 private queue",d.name,cfg["period_tx"],sha(d/"osr1_preflight.json"))

def report(local,name,full):
    d=path(name)
    cfg=preflight(local,d)
    if full:parent_check(local,cfg["preceding"],True)
    log=read(d/"build.log")
    need("DONE "+name in read(d/"status.log") and "GBE_V9_COMPLETE" in log
        and not re.search(r"^E:|Adm-4096",log,re.M),"unfinished route")
    sta=validate(d,reference=True)
    with contextlib.redirect_stdout(io.StringIO()):queue(name)
    sta.update(queue_sync_verified=24,reference=False)
    need(sta["seed"]==cfg["seed"] and len(sta["clocks"])==5,"unexpected map")
    bit=d/"prj_tasks/pnr_1/generate_bitstream/contest_board_v9.sbit"
    need(bit.resolve()==bit and bit.stat().st_size>10000,"file")
    return dict(run=name,sta=sta,pass_internal=sta["internal_pass"],external_pass=None,
              field_verified=False,mode=cfg["profile"],metric=False,private=True,port=52010,
              file=bit.as_posix(),sha=sha(bit),sources=sha(d/"osr1.json"),auditor=sha(Path(__file__)),
              epoch=cfg["grid"]["epoch"],grid=cfg["grid"]["grid"],preflight=sha(d/"osr1_preflight.json"),
              paced=True,wire="OSR1",preceding=cfg["preceding"],cadence_proof=cfg["byte_proof"])
if __name__=="__main__":
    loc,job=sys.argv[1:3]
    tail=sys.argv[3:]
    if len(tail)==2 and tail[0]=="--stage":stage(loc,job,tail[1])
    elif tail==["--check"]:print("VERIFIED",preflight(loc,path(job))["name"])
    else:
        need(tail in ([],["--save"]),"arguments")
        z=report(loc,job,not tail)
        p=ARCHIVE/"timing"/(job+".json")
        if tail and not p.exists():write(p,encode(json.dumps(z,sort_keys=True,indent=2)))
        need(load(p)==z,"timing differs")
        if tail:
            print(job,z["sta"]["gates"],z["sta"]["resources"])
        need(z["pass_internal"],"internal STA or resources")
        if not tail:print(json.dumps({k:v for k,v in z.items() if k!="sta"}))
