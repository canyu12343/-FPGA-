"""Pin-level startup tests for both OV5640s on the OSR2 Guard42 variant.

Observe SCCB through the production I2C master. The sensor peer commits
Group 0 on VSYNC. Its documented defaults can expose an unsafe selection
order in simulation, not prove what a particular physical sensor does.
"""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

from board19_pins import OUT, raw, check, create, sha, change, command
import stage_osr2_guard as design
import board19_osr2_guard_pins as pins

HERE = Path(__file__).resolve().parent
BASE = HERE.parent/"v10_verify/tb_camera_sccb_v10.sv"
PEER = HERE/"tb_osr2_clock_peer.svh"
CASES = tuple(i for i in range(1,14) if i!=10)
JOBS = ("legacy","guard","timeout")


def script():
    source = raw(BASE)
    check(sha(source)=="f6e18bcfb8af3ad14724abbce228ac7a30f17d1c18e4908e42abeee61f5a55d0",
          "unexpected SCCB fixture")
    source = change(source,b"module tb_camera_sccb_v10;",b"""module tb_camera_sccb_v10 #(
    parameter LEGACY=0, SHORT_TIMEOUT=0, TRIAL=0
);
    wire boot_fault;
`ifdef LEGACY_BOARD
    assign boot_fault=0;
`endif
""")
    source = change(source,b".AE_CYCLES(12)) d(",b""".AE_CYCLES(12),.I2C_TIMEOUT(SHORT_TIMEOUT?8:270000)) d(
`ifndef LEGACY_BOARD
        .startup_fault(boot_fault),
`endif""")
    anchor = b"    function integer slot(input [15:0] sub);"
    source = change(source,anchor,raw(PEER)+b"\n"+anchor)
    source = change(source,b"            k=slot(sub);\n            if(sub==",b"""            startup_write(bus,sub,value);
            k=slot(sub);
            if(sub==""")
    source = change(source,b"else if(pos==3)store_byte(bus,sub,rx);\n                            drive[bus]=0;",
                    b"""else if(pos==3)store_byte(bus,sub,rx);
                            if(pos==3 && bus==victim && !fired && injection==9 && sub==16'h3036)begin
                                drive[bus]=1;fired=1;
                            end else drive[bus]=0;""")
    source = change(source,b"else if(sub==16'h300b)tx=8'h40;",b"""else if(sub==16'h300b)tx=8'h40;
                            else if(sub>=16'h3000 && sub<16'h3200)startup_read(bus,sub,tx);""")
    source = change(source,b"            rst=0;wait(done);@(negedge clk);",b"""            clear_test();
            rst=0;wait(done);@(negedge clk);
            if(injection)negative();
            else begin
                accepted_start();""")
    source = change(source,b",le,lg,errs,addr,got,exp);",b",le,lg,errs,addr,got,exp);\n            end")
    source = change(source,b"""    integer i;
    initial begin
        start();""",b"""    integer i;
    initial begin
        if(SHORT_TIMEOUT)begin injection=10;victim=1;start();$finish;end
        start();
        if(LEGACY || TRIAL)$finish;""")
    source = change(source,b"""        $finish;
    end
    initial begin #6000000;""",b"""        for(victim=1;victim<=2;victim=victim+1)
            for(injection=1;injection<=13;injection=injection+1)
                if(injection!=10)start();
        injection=0;victim=1;start();
        $display("PASS restart after reset");
        $finish;
    end
    initial begin #48000000;""")
    return source


def setup(d):
    check(design.verify(d)["guard42"],"wrong camera mode")
    before,_ = design.baseline.source(d)
    names = (design.ROM,design.INIT,"i2c_master.v")
    original = {n:before[n] for n in names}
    current = {n:raw(d/"src"/n) for n in names}
    def make(files):
        words = design.words(files[design.ROM])
        return dict(files,**{"tb.sv":script(),"expected.hex":"".join(f"{w:06x}\n" for w in words).encode()})
    fixtures = {k:make(original if k=="legacy" else current) for k in JOBS}
    top = raw(d/"src"/design.TOP)
    check(top.count(b"_reset = cam_por[19] && !camera_startup_fault;")==2 and
          top.count(b".startup_fault(camera_startup_fault)")==1,"guard not wired to both reset pins")
    metadata = dict(run=d.name,source=sha(raw(d/"assembly.json")),script=sha(raw(Path(__file__))),
                    hardware=False,reset_registers="OV5640 v2.01",oscillator_from_drawing_hz=24000000,
                    physical_vco_measured=False,startup_fuses_known=False,
                    masters={k:{f:sha(data) for f,data in files.items()} for k,files in fixtures.items()})
    return fixtures,metadata


def evaluate(name,text,trial=False):
    check("FATAL" not in text and "ERROR" not in text,"guard test invalid")
    old = "START legacy=1 nominal=840,840 readback=0,0 release=0"
    new = "START legacy=0 nominal=784,784 readback=14,14 release=2"
    if name=="legacy":
        check(text.count(old)==1,"legacy hazard not reproduced")
        return dict(counterexample=True,conditional_peak_mhz=840)
    rejects = re.findall(r"^REJECT case=(\d+) eye=(\d+) reg=([a-fA-F0-9]+) flags=([0-9a-fA-F]+)",text,re.M)
    if name=="timeout":
        check(rejects==[("10","1","300a","4")],"SCCB timeout not rejected")
        return dict(timeout=True)
    check(text.count(new)==(1 if trial else 4),"guarded starts incomplete")
    if not trial:
        check([(int(c),int(b)) for c,b,_,_ in rejects]==[(i,j) for j in (1,2) for i in CASES],
              "camera fault coverage incomplete")
        check(all(t in text for t in ("PASS SCCB shadow","PASS missing VSYNC","PASS NACK,",
                                     "PASS restart after reset")),"legacy SCCB behavior changed")
    return dict(rejected=len(rejects),good_starts=text.count(new),conditional_peak_mhz=784)


def execute(d,folder,trial=False):
    fixtures,_ = setup(d)
    oss = Path(os.getenv("PG200_OSS","D:/cerc01/oss-cad-suite"))
    env = dict(os.environ,PATH=os.pathsep.join([str(oss/"bin"),str(oss/"lib"),os.environ["PATH"]]))
    for name in ("timeout","legacy","guard"):
        cwd = folder/name
        cwd.mkdir()
        for k,v in fixtures[name].items():
            create(cwd/k,v)
        tb = "tb_camera_sccb_v10"
        flags = [f"-P{tb}.LEGACY={int(name=='legacy')}",f"-P{tb}.SHORT_TIMEOUT={int(name=='timeout')}",
                 f"-P{tb}.TRIAL={int(trial)}"]
        if name=="legacy":
            flags.append("-DLEGACY_BOARD")
        command([oss/"bin/iverilog.exe","-g2012","-s",tb,*flags,"-o","sim.vvp",
                 "i2c_master.v",design.ROM,design.INIT,"tb.sv"],cwd,env,cwd/"compile.log")
        proc = subprocess.run([oss/"bin/vvp.exe","sim.vvp"],env=env,cwd=cwd,capture_output=True,
                              timeout=2700,creationflags=subprocess.CREATE_NO_WINDOW|subprocess.IDLE_PRIORITY_CLASS)
        log = proc.stdout+proc.stderr
        create(cwd/"events.txt",log)
        text = log.decode("ascii")
        print(name,text[-390:],flush=True)
        check(not proc.returncode,"startup proof failed")
        print(name,evaluate(name,text,trial),flush=True)


def verify(d,seal=False):
    folder = pins.location(d,"startup")
    fixtures,meta = setup(d)
    runs = {}
    for name in JOBS:
        cwd = folder/name
        check(all(raw(cwd/f)==b for f,b in fixtures[name].items()),"SCCB stimulus changed")
        log = raw(cwd/"events.txt")
        runs[name] = dict(evaluate(name,log.decode("ascii")),log=sha(log),vvp=sha(raw(cwd/"sim.vvp")),
                          compile=sha(raw(cwd/"compile.log")))
    record = json.dumps(dict(meta,jobs=runs),sort_keys=True,indent=2).encode("ascii")
    if seal:
        create(folder/"startup.json",record)
    check(raw(folder/"startup.json")==record,"guard verification changed")
    return sha(record)


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    group = p.add_mutually_exclusive_group()
    group.add_argument("--trial",action="store_true")
    group.add_argument("--simulate",action="store_true")
    opt = p.parse_args()
    target = design.run_path(opt.run)
    if opt.trial:
        with tempfile.TemporaryDirectory(dir=OUT,prefix="board19_start_") as trial:
            execute(target,Path(trial),True)
    else:
        if opt.simulate:
            wd = pins.location(target,"startup")
            wd.mkdir()
            execute(target,wd)
        print("Guard startup",verify(target,opt.simulate))
