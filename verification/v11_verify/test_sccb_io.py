"""Independent E94 regression and E95 edge-delay sweep at the active command rate."""
from dev_pixels import WORK,RESULTS,Path,sha,store,require,stamp,ROOT
from test_scene import BIN,TemporaryDirectory,os,subprocess
from sccb_turnaround import turnaround
from light_stage import run_dir,check
import itertools,argparse,hashlib


def run(parent):
    base=run_dir(parent)
    source=base/"src"
    cfg=check(parent)
    stages=["i2c_master.v","ov5640_dual_init_sync.v","ov5640_init_rom_v4.v"]
    orig=(source/stages[0]).read_bytes()
    fixed=turnaround(orig)
    control=(source/stages[1]).read_text(encoding="utf-8")
    require("2'd2, cur_bus, 1'b0, xfer_rd, 1'b1" in control and
            "CLK_FREQ    = 27000000" in (source/"contest_board_v9.v").read_text(encoding="utf-8"),"active rate")
    tb=Path(__file__).with_name("tb_sccb_io.sv")
    system=ROOT/"verification/v10_verify/tb_camera_sccb_v10.sv"
    sources={p.name:sha(p) for p in [tb,system,Path(__file__),tb.with_name("sccb_turnaround.py"),
                    source/"contest_board_v9.v",*[source/k for k in stages]]}
    env=dict(os.environ,PATH=os.pathsep.join((str(BIN),str(BIN.parent/"lib"),os.environ["PATH"])))
    rows=[]
    fails=[]
    with TemporaryDirectory(dir=WORK) as tmp:
        master=Path(tmp)/stages[0]
        master.write_bytes(fixed)
        def bench(top,rtl,params):
            tests=[f"-P{top.stem}.{k}={v}" for k,v in params.items()]
            subprocess.run([BIN/"iverilog.exe","-g2012","-s",top.stem,*tests,"-o","test.vvp",*rtl,top],
                          cwd=tmp,env=env,check=True,timeout=40)
            return subprocess.run([BIN/"vvp.exe","test.vvp"],env=env,cwd=tmp,capture_output=True,text=True,timeout=180)
        for bus in (1,2):
            before=bench(tb,[source/stages[0]],dict(BUS=bus,FALL_NS=50,DATA_FALL=0))
            require(before.returncode and "start hold" in before.stdout,"E94 asymmetric control not reproduced")
            fails.append(dict(bus=bus,reason="extra start before STOP",data_fall_ns=0,clock_fall_ns=50))
        print("CONTROL",fails,flush=True)
        for config in itertools.product([1,2],[0,300],[0,300],[0,300],[0,300],[100,900]):
            params=dict(zip(("BUS","RISE_NS","FALL_NS","DATA_RISE","DATA_FALL","VALID_NS"),config,strict=True))
            v=bench(tb,[master],params)
            require(v.returncode==0 and v.stdout.startswith("PASS"),(params,v.stdout,v.stderr))
            timing=[float(x) for x in v.stdout.splitlines()[0].split()[5:]]
            require(len(timing)==7,"missing bus measurements")
            rows.append(dict(case=params,ns=timing))
        # Same dual sensor controller, both late and missing VSYNC, readback
        # mismatch, retry, VTS arbitration and NACK. Time is scaled here.
        v=bench(system,[master,*[source/s for s in stages[1:]]],{})
        print(v.stdout[-450:],flush=True)
        require(not v.returncode and v.stdout.count("PASS")==3,"dual camera contract")
    lo=list(map(min,zip(*(x["ns"] for x in rows))))
    path=RESULTS/("bus_witness_"+stamp()+".json")
    receipt=dict(parent=parent,ctrl=fails,input=cfg["files"][stages[0]],output=hashlib.sha256(fixed).hexdigest(),
            sources=sources,tests=rows,limits_ns=[1300,600,600,600,1300,600,100],minima=lo,
            order=["low","high","start_hold","stop_setup","bus_free","restart_setup","data_setup"],
            digital_only=True,feedback=v.stdout,passed=True)
    require(all(a>=b for a,b in zip(lo,receipt["limits_ns"],strict=True)),"wrong minima")
    print("PASS",len(rows),lo,path.name,store(path,receipt),flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("parent")
    run(cli.parse_args().parent)
