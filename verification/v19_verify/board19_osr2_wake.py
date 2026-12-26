"""Measure the offset between camera-wake transactions in FPGA clock ticks.

This pin-level test uses the staged I2C master, initialization controller
and both guarded ROMs, including production POR, software reset and SCL
divisors. It ends at entry to AE settling. The sensor frame response is
deliberately not inferred from command timing.
"""
import argparse
import json
from pathlib import Path
import os
import re
import subprocess

import board19_osr2_startup as test
import board19_osr2_guard_pins as pins
import stage_osr2_guard as design
from board19_pins import change, check, raw, create, sha, command


def recipe(d):
    receipt = test.verify(d)
    fixture = test.setup(d)[0]["guard"]
    top = raw(d/"src"/design.TOP)
    for token in (b"CLK_FREQ    = 27000000",b"POR_CYCLES  = 675000",b"RST_CYCLES  = 270000",
                  b"AE_CYCLES   = 27000000",b".clk(clk), .rst(rst || !cam_por[19])"):
        check(top.count(token)==1,"changed board "+str(token))
    text = change(fixture["tb.sv"],b".CLK_FREQ(1000000)",b".CLK_FREQ(27000000)")
    text = change(text,b".POR_CYCLES(4),.RST_CYCLES(4),.AE_CYCLES(12)",
                  b".POR_CYCLES(675000),.RST_CYCLES(270000),.AE_CYCLES(27000000)")
    text = change(text,b"task automatic startup_write",b"""
    integer tick27=0;
    always @(negedge clk)begin
        if(rst)tick27=0;
        else tick27=tick27+1;
        if(!rst && d.st==d.S_AE_SETTLE)begin
            accepted_start();
            $display("ENTER_AE %0d",tick27);
            $finish;
        end
        if(!rst && boot_fault)$fatal(1,"guard refused nominal sequence");
    end
task automatic startup_write""")
    text = change(text,b"        if(writes[bus]<260)begin",b"""        if(sub==16'h3008 || sub==16'h3037 || sub==16'h3036 || sub==16'h3103)
            $display("WRITE %0d %0d %04x %02x",tick27,bus,sub,value);
        if(writes[bus]<260)begin""")
    fixture["tb.sv"] = text
    return fixture,receipt


def execute(d):
    folder = pins.location(d,"wake")
    fixture,_ = recipe(d)
    folder.mkdir()
    for name,blob in fixture.items():
        create(folder/name,blob)
    oss = Path(os.getenv("PG200_OSS","D:/cerc01/oss-cad-suite"))
    env = dict(os.environ,PATH=os.pathsep.join([str(oss/"bin"),str(oss/"lib"),os.environ["PATH"]]))
    command([oss/"bin/iverilog.exe","-g2012","-s","tb_camera_sccb_v10","-o","wake.vvp",
             "i2c_master.v",design.ROM,design.INIT,"tb.sv"],folder,env,folder/"compile.log")
    with (folder/"events.txt").open("xb") as events:
        result = subprocess.run([oss/"bin/vvp.exe","wake.vvp"],cwd=folder,env=env,stdout=events,
                                stderr=subprocess.STDOUT,timeout=2400,
                                creationflags=subprocess.CREATE_NO_WINDOW | subprocess.IDLE_PRIORITY_CLASS)
    check(not result.returncode,str(raw(folder/"events.txt")[-350:]))


def inspect(d,seal):
    folder = pins.location(d,"wake")
    fixture,receipt = recipe(d)
    check(all(raw(folder/n)==v for n,v in fixture.items()),"changed wake model")
    log = raw(folder/"events.txt")
    text = log.decode("ascii")
    check("FATAL" not in text and "ERROR" not in text and
          "START legacy=0 nominal=784,784 readback=14,14 release=2" in text,"failed startup")
    writes = [(int(t),int(eye),int(a,16)*256+int(v,16)) for t,eye,a,v in
              re.findall(r"^WRITE (\d+) (\d+) ([0-9a-f]{4}) ([0-9a-f]{2})",text,re.M)]
    order = [0x310311,0x300882,0x300842,0x303714,0x303662,0x303713,0x300842,0x303662,0x310303]
    check([(eye,w) for t,eye,w in writes]==[(e,w) for e in (1,2) for w in order]+
          [(1,0x300802),(2,0x300802)],"SCCB order or release count changed")
    enter, = [int(t) for t in re.findall(r"^ENTER_AE (\d+)",text,re.M)]
    dt = writes[-1][0]-writes[-2][0]
    check(writes[0][0]>675000 and all(writes[i+1][0]-writes[i][0]>270000 for i in (1,10))
          and enter>writes[-1][0] and 36*270<=dt<48*270,"unexpected production clock timing")
    summary = dict(run=d.name,staged=receipt,reader=sha(raw(Path(__file__))),
                   events=sha(log),vvp=sha(raw(folder/"wake.vvp")),
                   release_delta_ticks=dt,release_delta_us=dt/27,enter_ae_ticks=enter,
                   write_ticks=writes,clock_hz=27_000_000,clock_ratio_verified=True,
                   physical_frame_skew_measured=False,external_pass=None)
    body = json.dumps(summary,sort_keys=True,indent=2).encode("ascii")
    if seal:
        create(folder/"wake.json",body)
    check(body==raw(folder/"wake.json"),"changed wake proof")
    print("PASS simulated release",dt,"ticks",dt/27,"us",enter,"ticks to settle",sha(body))


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("--simulate",action="store_true")
    opt = p.parse_args()
    target = design.run_path(opt.run)
    if opt.simulate:
        execute(target)
    inspect(target,opt.simulate)
