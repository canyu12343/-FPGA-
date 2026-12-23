"""Independent asynchronous output check, through the public ports only."""
import json
import os
from pathlib import Path
import subprocess
import argparse
import numpy as np
from datetime import datetime
from panel_test import OUT, HERE, DUT, make_scene, overlay, vector, signature, sha


def run(src,hz=0):
    d=OUT/datetime.now().strftime("async_%Y%m%d_%H%M%S_%f")
    obj=d/"obj"
    obj.mkdir(parents=True)
    print(d.name,flush=True)
    cpp=HERE/"panel_stream.cpp"
    before=signature(src)
    packed,box,point=make_scene()
    packed.astype("<u2").tofile(d/"sample.bin")
    words=[int(vector(box,xyz,flags),16).to_bytes(24,"little")
           for xyz,flags in [(point,0xd064),([-10000,0,1],0xdc00)]]
    (d/"words.bin").write_bytes(b"".join(words))
    with (d/"images.bin").open("wb") as f:
        for live,xyz,z in [(False,None,(3,)*5),(True,point,(0,1,2,1,0)),(True,None,(3,)*5)]:
            overlay(packed,box,xyz,None,live,z).astype("<u4").tofile(f)
        if hz:
            for xyz,z in [(point,(0,1,2,1,0)),(None,(3,)*5)]:
                overlay(packed,box,xyz,hz,True,z).astype("<u4").tofile(f)
    oss=Path(os.environ.get("PG200_OSS","D:/cerc01/oss-cad-suite"))
    mingw=Path(os.environ.get("PG200_MINGW","D:/computer/mingw64/bin"))
    inc=oss/"share/verilator/include"
    env=dict(os.environ,PATH=os.pathsep.join([str(mingw),str(oss/"bin"),os.environ["PATH"]]),
             VERILATOR_ROOT=str(inc.parent))
    def call(name,cmd,timeout=600):
        path=d/(name+".log")
        print(name,flush=True)
        with path.open("wb") as log:
            p=subprocess.run(cmd,cwd=d,env=env,stdout=log,stderr=subprocess.STDOUT,timeout=timeout)
        if p.returncode or name=="run":print(path.read_text("utf-8",errors="replace")[-1100:])
        if p.returncode:raise RuntimeError(name)
    call("verilate",[oss/"bin/verilator_bin.exe","--cc","--Mdir",obj,"--top-module","contest_view_v11",
        "-Wno-WIDTH","-Wno-UNUSED","-Wno-DECLFILENAME","-Wno-CASEINCOMPLETE",*(src/n for n in DUT)])
    call("compile",[mingw/"g++.exe","-Wno-attributes","-O1","-std=c++17","-I"+str(obj),"-I"+str(inc),
        "-I"+str(inc/"vltstd"),cpp,inc/"verilated.cpp",inc/"verilated_threads.cpp",*sorted(obj.glob("*.cpp")),
        "-lpsapi","-o","panel.exe"])
    call("run",[d/"panel.exe",str(hz)],1800)
    if "PASS async full scan" not in (d/"run.log").read_text() or signature(src)!=before:
        raise RuntimeError("async raster")
    evidence=dict(before,cpp=sha(cpp),driver=sha(Path(__file__)),hz=hz,pixels=921600*(76 if hz else 3),
                  synthetic=True,files={p.name:sha(p) for p in d.glob("*.log")})
    (d/"async.json").write_text(json.dumps(evidence,sort_keys=True),encoding="utf-8")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("src",type=Path,nargs="?",default=OUT/"rtl")
    p.add_argument("--hz",type=int,choices=[30,42,60],default=0)
    args=p.parse_args()
    run(args.src.resolve(),args.hz)
