"""Portable deterministic 720p96 production runner. No PC connection or scene data."""
import argparse, hashlib, json, platform, re, shutil, subprocess, sys, time
from pathlib import Path

ROOT = Path(__file__).resolve().parent

def check(condition, reason):
    if not condition:
        raise ValueError(reason)

def digest(blob):
    return hashlib.sha256(blob).hexdigest()

def verify():
    raw = (ROOT/"job.json").read_bytes()
    obj = json.loads(raw)
    for key,h in obj["files"].items():
        p = (ROOT/key).resolve(strict=True)
        check(ROOT in p.parents and digest(p.read_bytes()) == h, "source changed "+key)
    check(len(obj["rtl"]) == len(set(obj["rtl"])) == 23, "expected 23 compilation units")
    check(all(f in obj["files"] and re.fullmatch(r"(?:fpga_core|fpga_sys)/\w+\.v", f)
              for f in obj["rtl"]), "unexpected file")
    cfg = json.loads((ROOT/"docs/v7_verify/production_config_v7.json").read_text())
    check([cfg[k] for k in ("IMG_W","IMG_H","DMAX","FRAC","BUF_ROWS","USE_SWAP_BUF",
            "USE_V6_FB","USE_ZNCC","USE_REMAP_SCHED","STRICT_MASK","STRICT_C63")]
          == [1280,720,96,6,64,1,1,1,1,1,1], "unexpected configuration")
    check(all(re.fullmatch("[A-Z0-9_]+",k) and type(v) is int for k,v in cfg.items()), "parameter types")
    check("FB_MODE_II2" not in cfg,"unexpected II")
    params = [f"-G{k}={v}" for k,v in cfg.items()] + ["-GFB_MODE_II2=0"]
    return digest(raw),obj["rtl"],params

def do(args):
    fingerprint,rtl,params = verify()
    print("Verified",fingerprint,flush=True)
    if args.check:
        return
    check(platform.system()=="Linux", "run on remote Linux only")
    versions={}
    for command in ("verilator","g++","make"):
        check(shutil.which(command),"missing "+command)
        versions[command]=subprocess.check_output([command,"--version"],text=True).splitlines()[0]
    check(re.search(r"Verilator [5-9]\.",versions["verilator"]), "need Verilator 5+")
    output=ROOT/"a3_result"
    output.mkdir(exist_ok=False)
    build=output/"obj"
    switches="WIDTH CASEINCOMPLETE UNSIGNED CMPCONST UNUSED UNOPTFLAT DECLFILENAME BLKSEQ LATCH".split()
    cmd=["verilator","-DV7_CHECK","--cc","--exe","--build","-j",str(args.jobs),
         "--Mdir",str(build),"--top-module","stereo_vision_top","-CFLAGS","-std=c++17",
         *["-Wno-"+w for w in switches],*params,*rtl,str(ROOT/"docs/v7_verify/sim_720p_verilator_v7.cpp")]
    start=time.monotonic()
    with (output/"compile.log").open("xb") as log:
        print("build",versions,flush=True)
        subprocess.run(cmd,cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    compiled=time.monotonic()
    print("Running 30 complete frames",flush=True)
    with (output/"swap1_II1_run.log").open("xb") as log:
        subprocess.run([str(build/"Vstereo_vision_top"),"30"],cwd=ROOT,stdout=log,stderr=subprocess.STDOUT,check=True)
    elapsed=time.monotonic()-compiled
    check(verify()==(fingerprint,rtl,params),"inputs changed")
    raw=(output/"swap1_II1_run.log").read_bytes()
    text=raw.decode("ascii")
    lines=text.splitlines()
    check(len(lines)==31 and lines[0]=="grid=identity epoch=1 crc=5a0a959d verified=1 commit_wait=3730", "unverified grid")
    for i,line in enumerate(lines[1:],1):
        tokens=dict(t.split("=",1) for t in line.split())
        check(tokens["frame"]==str(i) and tokens["ok"]=="1" and re.fullmatch("[a-f0-9]{8}",tokens["crc32"]),"invalid frame")
    value=dict(manifest=fingerprint,os=platform.system(),versions=versions,
               params=params,command_frames=30,build_s=round(compiled-start,3),
               simulation_s=round(elapsed,3),run_sha256=digest(raw),
               compile_sha256=digest((output/"compile.log").read_bytes()),run_log=text)
    result=output/"a3.json"
    with result.open("x",encoding="ascii") as f:
        json.dump(value,f,sort_keys=True,indent=2)
    print("Completed",digest(result.read_bytes()),"run",digest(raw),"seconds",round(elapsed,3))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--check", action="store_true")
    p.add_argument("--jobs", choices=[1,2],type=int,default=2)
    do(p.parse_args())

