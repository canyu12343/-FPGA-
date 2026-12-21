"""Nonmetric row-image preflight and independent five-domain STA receipt."""
from row_board_v10 import (check,path,read,sha,need,encode,patch,write,ARCHIVE,HERE,ROOT,
                           os,re,sys,struct,zlib,Path,json,contextlib,io)
from board_report import validate
from check_queue_sync import verify as queue
from direct_board import TB,OSS,subprocess
from row_sim_v10 import check as engine_check

def raw_packet_test(d,cfg,generate=False):
    e=cfg["grid"]["epoch"]
    source=read(TB)
    for token in ("contest_mac_v9 dut","mac_reference_v9 ref0"):
        source=patch(source,token,token.replace(" "," #(.EPOCH(16'd%d)) "%e))
    f=d/"row_tb.sv"
    if generate:
        write(f,encode(source))
        env=dict(os.environ,PATH=os.pathsep.join((str(OSS),str(OSS.parent/"lib"),os.environ["PATH"])))
        subprocess.run([OSS/"iverilog.exe","-g2012","-s",TB.stem,"-o","row_mac.vvp",
                        "ref.v","src/contest_mac_v9.v",f],cwd=d,env=env,timeout=40,check=True)
        with (d/"row_tx.log").open("xb") as out:
            subprocess.run([OSS/"vvp.exe","row_mac.vvp"],cwd=d,env=env,timeout=60,stdout=out,check=True)
    need(f.read_bytes()==encode(source),"wrong TB")
    def packets(n):
        v=read(d/n)
        need("PASS direct MAC" in v and "FATAL" not in v and "ERROR" not in v,"pin exercise")
        return [bytes.fromhex(t.split()[3]) for t in v.splitlines() if t.startswith("TX ")]
    a,b=packets("tx.log"),packets("row_tx.log")
    need(len(a)==len(b)==36,"packet population")
    for u,v in zip(a,b):
        need(len(u)==len(v)==1494 and v[:70]==u[:70] and v[70:72]==struct.pack(">H",e)
             and u[72:-4]==v[72:-4] and zlib.crc32(v[8:-4])==int.from_bytes(v[-4:],"little"),
             "changed bytes outside epoch/FCS")
    return {n:sha(d/n) for n in ("row_tb.sv","row_tx.log","row_mac.vvp")}

def preflight(local,name,sim,generate=False):
    d=path(name)
    cfg=check(d,local)
    need(re.fullmatch(r"row_engine_\d{8}_\d{6}_\d{6}\.json",sim),"proof name")
    f=ARCHIVE/sim
    proof=json.loads(f.read_bytes())
    model=engine_check(proof,proof["name"])
    need(model["parent"]==name and model["manifest"]==sha(d/"row.json")
         and model["grid"]==cfg["grid"],"wrong simulated build")
    wire=raw_packet_test(d,cfg,generate)
    rec=dict(image=name,epoch=cfg["grid"]["epoch"],wire_proof=wire,sim=sim,sim_hash=sha(f),
             source=sha(d/"row.json"),auditor=sha(Path(__file__)),metric=False)
    p=d/"row_preflight.json"
    if generate:write(p,encode(json.dumps(rec,indent=2,sort_keys=True)))
    need(json.loads(p.read_bytes())==rec,"missing connection proof")
    return cfg

def ready(local,name):
    d=path(name)
    p=d/"row_preflight.json"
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
                file=bit.as_posix(),sha=sha(bit),sources=sha(d/"row.json"),auditor=sha(Path(__file__)),
                epoch=cfg["grid"]["epoch"],grid=cfg["grid"]["grid"],
                preflight=sha(d/"row_preflight.json"))

def confirm_parent(local,name):
    from camera_report import report as parent_report
    p=json.loads((path(name)/"row.json").read_bytes())["parent"]
    row=parent_report(local,p)
    need(row==json.loads((ARCHIVE/"timing"/(p+".json")).read_bytes()) and row["pass_internal"]
         and row["mode"]=="diagnostic_exposure","parent failed qualification")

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
