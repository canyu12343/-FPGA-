"""Run eight consecutive exposures in a matching-core child with anonymous pipes.

Only a checked synthetic reference may authorize a driver. Real camera
planes and their reconstructed Q6/flags are never written to storage.
"""
from pathlib import Path
import argparse
import hashlib
import os
import re
import subprocess
import time
from dev_pixels import np,require,get,sha,store,ROOT,WORK,RESULTS
from metric_trial import verify,trial_path,CODE


def stream_path(name):
    require(re.fullmatch(r"replay_\d{8}_\d{6}_\d{6}",name),"driver run ID")
    return WORK/name


def attest(build,stream):
    ident=verify(build)
    base=get(build/"lock.json")
    spec=get(stream/"lock.json")
    require(base["stage"]==spec["stage"],"RTL stage mismatch")
    def trace(record):
        table={}
        for h in record["entries"]:
            path=(ROOT/h["file"]).resolve()
            require(path.is_relative_to(ROOT) and path.is_file() and path not in table and
                    sha(path)==h["sha"].lower(),"source "+path.name)
            table[path]=h["sha"]
        return table
    old=trace(base)
    new=trace(spec)
    root=Path(__file__).parent
    for file in (build/"obj/metric.exe",root/"build_metric.ps1"):
        del old[file]
    for file in (stream/"obj/metric.exe",root/"build_stream.ps1",stream/"stream_core.cpp"):
        del new[file]
    require(new==old,"RTL or wrapper inputs changed")
    return dict(old=ident,new=sha(stream/"lock.json"),runner=sha(Path(__file__)))


def simulate(build,stream,eyes,identity,timeout=1800):
    require(eyes.shape==(8,480,640,2) and eyes.dtype==np.uint8 and eyes.flags.c_contiguous,"eyes")
    require(attest(build,stream)==identity,"matching identity")
    env=dict(os.environ)
    env["PATH"]=env.get("PG200_MINGW","D:/computer/mingw64/bin")+";"+env["PATH"]
    t=time.monotonic()
    process=subprocess.run([str(stream/"obj/metric.exe")],input=eyes.tobytes(),stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,cwd=stream,env=env,timeout=timeout,
                creationflags=subprocess.CREATE_NO_WINDOW|subprocess.BELOW_NORMAL_PRIORITY_CLASS)
    log=process.stderr.decode("ascii",errors="replace")
    require(process.returncode==0,"matching process "+str(process.returncode)+" "+log[-320:])
    require(len(process.stdout)==8*480*640*CODE.itemsize,"incomplete or extra bytes")
    out=np.frombuffer(process.stdout,CODE).reshape(8,480,640)
    passed=re.findall(r"PASS frame=(\d+) tx=307200 rx=307200 cycles=(\d+) loc_bad_cycles=(\d+)",log)
    require([int(k) for k,_,_ in passed]==list(range(1,9)),"continuity")
    require(attest(build,stream)==identity,"code drift")
    return out,dict(seconds=time.monotonic()-t,cycles=[int(k) for _,k,_ in passed],
            loc=[int(k) for _,_,k in passed],log=hashlib.sha256(log.encode("ascii")).hexdigest())


def proof(build,stream):
    from metric_pair_check import PREVIOUS,DIGEST
    ref=RESULTS/PREVIOUS
    require(sha(ref)==DIGEST,"reference changed")
    sample=get(ref)
    ident=attest(build,stream)
    branch="vertical"
    folder=build/sample["run"]/branch
    eyes=folder/"eyes.bin"
    require(sample["rtl"]==ident["old"] and sample["synthetic"] and
           sha(eyes)==sample["groups"][branch]["eyes"],"wave")
    source=np.fromfile(eyes,np.uint8).reshape(8,480,640,2)
    output,timing=simulate(build,stream,source,ident)
    digest=hashlib.sha256(output).hexdigest()
    require(digest==sample["groups"][branch]["codes"],"output differs")
    receipt=dict(source=ident,ref=DIGEST,output=digest,count=output.nbytes,synthetic=True)
    seal=store(stream/"equivalent.json",receipt,check=True)
    print("PASS streamed RTL bytes",output.nbytes,digest,timing,seal,flush=True)


def verified(build,stream):
    from metric_pair_check import PREVIOUS,DIGEST
    path=RESULTS/PREVIOUS
    require(sha(path)==DIGEST,"reference")
    original=get(path)
    receipt=get(stream/"equivalent.json")
    ident=attest(build,stream)
    require(receipt==dict(source=ident,ref=DIGEST,output=original["groups"]["vertical"]["codes"],
                    count=8*480*640*CODE.itemsize,synthetic=True),"driver proof")
    return ident


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("build")
    p.add_argument("stream")
    cfg=p.parse_args()
    proof(trial_path(cfg.build),stream_path(cfg.stream))
