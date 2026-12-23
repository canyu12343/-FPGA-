"""Isolated procedural face rig. Require the sealed D96 Q6 Verilator plus E99 replay."""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import os
import re
import shutil
import subprocess
import threading
from dev_pixels import cv2,get,sha,stamp,store,require
from metric_pairs import signature,trial_path
from handling_trial import capacity
from room_verify import pixels
import upright_rig as rig
import surface_frontiers as rtl


def version(build,assembly):
    exe=rtl.binary(assembly)
    return dict(core=signature(build),fixture=sha(Path(rig.__file__)),
          verifier=sha(Path(__file__)),assembly=assembly,cloud=sha(exe.parent.parent/"lock.json"),
          driver=sha(Path(rtl.__file__)))


def one(build,assembly,target,index,eyes):
    name=f"case_{index:02d}_0"
    d=target/name
    d.mkdir()
    eyes.tofile(d/"eyes.bin")
    env=os.environ.copy()
    if os.name=="nt":
        env["PATH"]=env.get("PG200_MINGW","D:/computer/mingw64/bin")+";"+env["PATH"]
    with (d/"cycles.log").open("xb") as out:
        result=subprocess.run([str(build/"obj/metric.exe"),"eyes.bin","codes.bin"],
            env=env,cwd=d,stdout=out,stderr=subprocess.STDOUT,timeout=3600,
            creationflags=getattr(subprocess,"CREATE_NO_WINDOW",0))
    log=(d/"cycles.log").read_text(errors="replace")
    frames=re.findall(r"PASS frame=(\d+) tx=307200 rx=307200 cycles=(\d+) loc_bad_cycles=(\d+)",log)
    require(result.returncode==0 and [int(x[0]) for x in frames]==list(range(1,9))
         and not sum(int(x[2]) for x in frames) and
         (d/"codes.bin").stat().st_size==8*480*640*3,"core failure "+name)
    entry=dict(name=name,eyes=sha(d/"eyes.bin"),codes=sha(d/"codes.bin"),cycles=sha(d/"cycles.log"),
               bad_cycles=0)
    store(d/"result.json",entry)
    values=rtl.run(rtl.binary(assembly),pixels(target,index,0,entry))
    return dict(entry,index=index,records=values)


def solve(build,assembly,jobs):
    start=version(build,assembly)
    require(shutil.disk_usage(build).free>6*2**30,"free space")
    cv2.setNumThreads(1)
    path=build/("upright_"+stamp())
    path.mkdir()
    print("BEGIN",path.name,flush=True)
    store(path/"source.json",start)
    mutex=threading.Lock()
    def drive(i):
        with mutex:
            capacity()
            images=rig.pairs(i)
        return one(build,assembly,path,i,images)
    result={}
    with ThreadPoolExecutor(jobs) as pool,(path/"progress.log").open("x") as journal:
        pending=[pool.submit(drive,i) for i in range(rig.TOTAL)]
        try:
            for future in as_completed(pending):
                entry=future.result()
                result[entry["index"]]=entry
                print(len(result),entry["name"],"PASS",file=journal,flush=True)
                print("rendered",len(result),flush=True)
        except BaseException:
            for f in pending:f.cancel()
            raise
    require(version(build,assembly)==start and len(result)==rig.TOTAL and
            len({r["eyes"] for r in result.values()})==rig.TOTAL,"source or roster")
    lock=store(path/"index.json",dict(software=start,physical=False,synthetic=True,development=True,
                data=[result[i] for i in range(rig.TOTAL)]))
    print("PASS",path.name,lock,flush=True)


def source(build,key,digest):
    require(re.fullmatch(r"upright_\d{8}_\d{6}_\d{6}",key),"directory")
    folder=build/key
    ledger=folder/"index.json"
    require(ledger.resolve()==ledger and sha(ledger)==digest,"manifest")
    info=get(ledger)
    require(info["synthetic"] and info["development"] and not info["physical"]
        and info["software"]==version(build,info["software"]["assembly"])
        and [e["index"] for e in info["data"]]==list(range(rig.TOTAL)),"drift")
    return folder,info["data"]


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("build")
    parser.add_argument("assembly")
    parser.add_argument("--jobs",type=int,choices=(1,2),default=1)
    a=parser.parse_args()
    solve(trial_path(a.build),a.assembly,a.jobs)
