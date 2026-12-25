"""Placement-independent dual-clock, pin-level OSC9 to OSR1 change control."""
from rows_pack_stage import PACK,PACER,MAC,pack_mac,pack_queue
from cadence_v10 import (locate as trace,verify as model,parse,ROOT,HERE,need,sha,
   write,digest,read,edit,encode,OUT,sys,Path,subprocess,os,datetime,re,json)
from camera_board import path
UNIT=ROOT/"hardware/pds_board_vga64/contest_v10"
QUEUE="contest_queue_v10.v"
CLOCKS=(1829,1800)
TESTS=((0,0),(11,0),(26,0),(5,1))
def run_dir(n):
    need(re.fullmatch(r"pinpack_\d{8}_\d{6}_\d{3}",n),"bad verifier")
    d=ROOT/".sim_out/v10"/n
    need(d.resolve()==d,"unexpected path")
    return d

def sources(parent,chart):
    d=path(parent);src=d/"src"
    m=json.loads((d/"component.json").read_bytes())
    v,p,manifest=model(chart)
    need(m["name"]==parent==manifest["parent"] and m["profile"]=="component_diagnostic" and
         m["grid"]["epoch"]==89 and m["grid"]["wire_id"]==0 and
         all(sha(src/k)==h for k,h in m["inputs"].items()) and
         sha(src/QUEUE)==sha(UNIT/QUEUE),"image/trace disagreement")
    files={k:(src/k).read_bytes() for k in ("contest_crc_v9.v","contest_mac_v9.v")}
    s=read(src/QUEUE)
    ref=edit(s,"module contest_queue_v10 #(","module queue_reference #(")
    oldmac=read(src/MAC)
    files["reference.v"]=encode(edit(ref,"contest_mac_v9 #(","standalone_osc9 #("))
    files["ref_mac.v"]=encode(edit(oldmac,"module contest_mac_v9 #(","module standalone_osc9 #("))
    files[MAC]=pack_mac(oldmac)
    files[QUEUE]=pack_queue(s)
    files["tb_pace_v10.sv"]=(HERE/"tb_pace_v10.sv").read_bytes()
    files["row_pack_pins.cpp"]=(HERE/"row_pack_pins.cpp").read_bytes()
    traces={}
    for clock in CLOCKS:
        f,rr=parse(v,clock,4)
        traces[clock]=sha(f)
        # A precise packet-ready time and the real last raw pixel plus commit.
        x=[z["launch"][:-1]+[z["last_pixel"],z["done"]] for z in rr]
        files[f"{clock}.ticks"]=encode("\n".join(" ".join(map(str,row)) for row in x)+"\nEND\n")
    return files,dict(parent=parent,chart=chart,parent_source=sha(d/"component.json"),binary=sha(p),
       traces={str(k):val for k,val in traces.items()},planner=sha(Path(__file__)),
       adapt=sha(HERE/"rows_pack_stage.py"),fragment=sha(PACK),pacer=sha(PACER),runner=sha(HERE/"check_row_pack.ps1"),inputs={k:digest(b) for k,b in files.items()})

def stage(n,parent,chart):
    d=run_dir(n)
    files,cfg=sources(parent,chart)
    (d/"src").mkdir(parents=True)
    for k,b in files.items():write(d/"src"/k,b)
    write(d/"inputs.json",encode(json.dumps(cfg,sort_keys=True,indent=2)))

def verify(n):
    d=run_dir(n)
    z=json.loads((d/"inputs.json").read_bytes())
    files,cfg=sources(z["parent"],z["chart"])
    p=d/"check.exe"
    need(z==cfg and len(files)==len(list((d/"src").iterdir())) and
         all((d/"src"/k).read_bytes()==b for k,b in files.items()) and
         p.resolve()==p and sha(p)==read(d/"signed.txt").strip().lower(),"changed simulator")
    return d,p,cfg

def evaluate(n,execute=False):
    d,p,info=verify(n)
    out=[]
    for line in CLOCKS:
        for phase,fault in TESTS:
            f=d/f"{line}_{phase}_{fault}.log"
            if execute:
                env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
                with f.open("xb") as s:
                    subprocess.run([p,d/"src"/f"{line}.ticks",str(phase),str(fault)],
                        cwd=d,env=env,stdin=subprocess.DEVNULL,stdout=s,timeout=300,check=True)
                print(line,read(f).strip(),flush=True)
            row=read(f).strip().split()
            need(row[0]=="PASS" and len(row)==11,"test status")
            a,b,count,size,peak,earlier,after,stable,partial,drain=map(int,row[1:])
            need((a,b)==(phase,fault) and count==(3601 if fault else 4800) and
                 size==1494*count and 0<peak<=28 and earlier==(4801 if fault else 6400)
                 and partial==fault*2 and after<count//3,"packet contract failure")
            out.append(dict(spacing=line,phase=a,fault=b,packets=count,bytes=size,peak=peak,
                 original=earlier,fast=after,regular=stable,partial=partial,urgent=drain,hash=sha(f)))
    proof=dict(engine=n,name=info["parent"],files=sha(d/"inputs.json"),binary=sha(p),
        queue=info["inputs"][QUEUE],mac=info["inputs"]["contest_mac_v9.v"],tests=out,live=False,protocol="OSR1")
    path=OUT/(n+".json")
    if execute:write(path,encode(json.dumps(proof,sort_keys=True,indent=2)))
    need(json.loads(path.read_bytes())==proof,"evidence differs")
    return proof
if __name__=="__main__":
    if sys.argv[1]=="stage":stage(*sys.argv[2:])
    else:
        need(sys.argv[1] in ("test","audit"),"operation")
        r=evaluate(sys.argv[2],sys.argv[1]=="test")
        print("PASS",r["engine"],sum(t["packets"] for t in r["tests"]),r["queue"])
