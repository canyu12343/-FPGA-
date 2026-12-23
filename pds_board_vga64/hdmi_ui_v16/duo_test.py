"""Offline proof for the exact RTL, pin-independent, no device or capture access."""
import argparse
import json
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import numpy as np
from duo_build import HERE,LITE,TOP,EYE,SCAN,proof,validate,replace,require
from duo_preview import synthetic,overlay
import test_live as original


def telemetry():
    from live_rx import Decoder
    for fps in (30,42):
        data=Decoder()
        for n in range(25):
            data.rows.append(dict(seq=n,cam_flags=63,mode=0,step=51,fault=0,errors=0,
                                  raster=(65520+15*n)%65536,left=(65515+n*fps//4)%65536,
                                  right=(65514+(n*fps+2)//4)%65536,reads=n,
                                  status_0502=0x81,echo=90))
        require(data.summary(fps)["internal_ok"],"unexpected rate failure")
        require(not data.summary(72-fps)["internal_ok"],"rate mismatch accepted")
        data.rows[-1]["right"]=data.rows[-2]["right"]
        require(not data.summary(fps)["internal_ok"],"frozen eye passed")
    print("PASS 30 and 42 Hz, rollover, wrong rate and stalled eye",flush=True)


def run(name):
    d=validate(name)
    src=d/"src"
    telemetry()
    expected=proof(d)
    require(not (d/"build.log").exists(),"do not replace proof on routed design")
    oss=original.LIB
    inc=oss/"share/verilator/include"
    gcc=Path(os.environ.get("PG200_MINGW","D:/computer/mingw64/bin"))
    env=dict(os.environ,VERILATOR_ROOT=str(inc.parent),
             PATH=os.pathsep.join([str(gcc),str(oss/"bin"),str(oss/"lib"),os.environ["PATH"]]))
    simenv=dict(env,PATH=os.pathsep.join([str(oss/"bin"),str(oss/"lib"),os.environ["PATH"]]))
    def call(name,cmd,limit=900):
        log=d/(name+".log")
        print(name,flush=True)
        with log.open("wb") as output:
            chosen=simenv if cmd[0].name in ("iverilog.exe","vvp.exe") else env
            p=subprocess.run(cmd,cwd=tmp,env=chosen,stdout=output,stderr=subprocess.STDOUT,timeout=limit)
        out=log.read_text(errors="replace")
        if p.returncode or out:print(out[-1200:],flush=True)
        require(not p.returncode and "FATAL" not in out,f"{name} exit={p.returncode}")
        return out

    with TemporaryDirectory(dir=d) as temp:
        tmp=Path(temp)
        call("top",[oss/"bin/iverilog.exe","-g2012","-tnull","-i","-s","hdmi_live_v15",
                    *sorted(src.glob("*.v"))])
        tb=(LITE/"tb_live_eye.sv").read_text()
        tb=replace(tb,"wire [7:0] q","wire [15:0] q")
        tb=replace(tb,"@(negedge clk);\n                end",
                   "@(negedge clk);din=din^8'h5a;\n                end")
        tb=replace(tb,"q!==expected","q!=={expected,(expected^8'h5a)}")
        (tmp/"eye.sv").write_text(tb)
        for top,files in [("tb_live_eye",[src/EYE,tmp/"eye.sv"]),("tb_duo",[src/SCAN,HERE/"tb_duo.sv"]),
                          ("tb_duo_store",[src/EYE,HERE/"tb_duo_store.sv"])]:
            call(top+"_compile",[oss/"bin/iverilog.exe","-g2012","-s",top,"-o","tb.vvp",*files])
            out=call(top,[oss/"bin/vvp.exe","tb.vvp"])
            require("PASS " in out and "ERROR:" not in out,top)
        original.bench("io",[src/TOP,src/SCAN,src/"live_report.v",src/"uart_tx_8n2.v",
                             original.MODEL],["-s","GRS_INST"])
        scene=synthetic()
        extreme=(np.full_like(scene[0],0xffff),np.zeros_like(scene[1]))
        with (tmp/"eyes.bin").open("wb") as target:
            for frame in (*scene,*extreme):frame.astype("<u2").tofile(target)
        with (tmp/"frames.bin").open("wb") as target:
            for images,live,rates,masked in [
                (scene,(False,False),(None,None),False),
                (scene,(True,True),(None,None),False),
                (scene,(True,True),(30,42),False),
                (extreme,(True,True),(30,42),False),
                (scene,(False,True),(None,42),True),
                (scene,(True,False),(None,None),False),
                (scene,(True,True),(None,None),False)]:
                overlay(images,rates,live,masked).astype("<u4").tofile(target)
        obj=tmp/"obj"
        call("translate",[oss/"bin/verilator_bin.exe","--cc","--Mdir",obj,"--top-module","live_scan",
                          "-Wno-WIDTH","-Wno-UNUSED","-Wno-DECLFILENAME",src/SCAN])
        call("compile",[gcc/"g++.exe","-Wno-attributes","-O1","-std=c++17","-I"+str(obj),
                        "-I"+str(inc),"-I"+str(inc/"vltstd"),HERE/"duo_reference.cpp",
                        inc/"verilated.cpp",inc/"verilated_threads.cpp",*sorted(obj.glob("*.cpp")),
                        "-lpsapi","-o","duo.exe"])
        log=call("compare",[tmp/"duo.exe"],1800)
        require("PASS 65 scans, 59904000 visible RGB pixels, 80437500 timing cycles" in log,
                "incomplete comparisons")
    require(proof(validate(name))==expected,"build or tests changed during simulation")
    with (d/"simulation.json").open("x") as f:json.dump(expected,f,sort_keys=True)
    print("PASS direct RGB viewfinder",name,flush=True)


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("run")
    run(cli.parse_args().run)
