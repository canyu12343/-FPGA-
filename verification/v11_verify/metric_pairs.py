"""Render a new burst and independent future exposures, never real camera data."""
import argparse
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor,as_completed
import os
import subprocess
import re
import time
from dev_pixels import np,cv2,stamp,get,store,sha,require
from metric_trial import trial_path, verify
from bench_room import sequence


def write(build,cache,name,pairs):
    dest = cache/name
    dest.mkdir(exist_ok=False)
    require(pairs.shape==(8,480,640,2) and pairs.dtype==np.uint8,"gray pairs")
    pairs.tofile(dest/"eyes.bin")
    env = dict(os.environ)
    if os.name=="nt":
        env["PATH"] = env.get("PG200_MINGW","D:/computer/mingw64/bin")+";"+env["PATH"]
    with (dest/"cycles.log").open("xb") as log:
        task = subprocess.run([str(build/"obj/metric.exe"),"eyes.bin","codes.bin"],env=env,cwd=dest,
                stdout=log,stderr=subprocess.STDOUT,timeout=2400,
                creationflags=getattr(subprocess,"BELOW_NORMAL_PRIORITY_CLASS",0))
    msg = (dest/"cycles.log").read_text(errors="replace")
    frame = re.findall(r"PASS frame=(\d+) tx=307200 rx=307200 cycles=(\d+) loc_bad_cycles=(\d+)", msg)
    require(task.returncode==0 and [int(x[0]) for x in frame]==list(range(1,9)),name+" "+msg[-172:])
    require((dest/"codes.bin").stat().st_size==8*480*640*3,"truncated")
    row = dict(name=name,eyes=sha(dest/"eyes.bin"),codes=sha(dest/"codes.bin"),
               cycles=sha(dest/"cycles.log"),bad_cycles=sum(int(x[2]) for x in frame))
    store(dest/"result.json",row)
    return row


def pair_set():
    # Same nuisance realizations and physical object. Frames 9..16 have fresh
    # exposure and sensor noise. No recycled observation verifies its own pose.
    for k in range(16):
        for part in (0,1):
            yield k,part
    for k in range(16,20):
        yield k,0


def signature(build):
    return dict(core=verify(build),driver=sha(Path(__file__)),
                rig=sha(Path(__file__).with_name("bench_room.py")))


def cases(build,jobs):
    cv2.setNumThreads(1)
    directory = build/("room_"+stamp())
    directory.mkdir()
    lock = signature(build)
    store(directory/"lock.json",lock)
    print(directory,flush=True)
    def drive(key):
        then = time.monotonic()
        index,part = key
        pixels = sequence(index,part)[0]
        record = write(build,directory,f"case_{index:02d}_{part}",pixels)
        return dict(record,index=index,part=part,seconds=round(time.monotonic()-then,2))
    roster = list(pair_set())
    result = {}
    with ThreadPoolExecutor(max_workers=jobs) as pool,(directory/"progress.log").open("x") as journal:
        pending = {pool.submit(drive,item):item for item in roster}
        try:
            for future in as_completed(pending):
                r = future.result()
                result[pending[future]]=r
                message = f'{len(result)}/{len(roster)} {r["name"]} {r["seconds"]} s {r["bad_cycles"]} bad'
                print(message,flush=True)
                print(message,file=journal,flush=True)
        except BaseException:
            for job in pending:
                job.cancel()
            raise
    require(lock==signature(build),"changed")
    for k in range(16):
        require(result[k,0]["eyes"]!=result[k,1]["eyes"],"repeated input")
    print(directory.name,store(directory/"index.json",dict(inputs=lock,synthetic=True,
                physical=False,rtl=True,records=[result[item] for item in roster])))


if __name__=="__main__":
    p = argparse.ArgumentParser()
    p.add_argument("build")
    p.add_argument("--jobs",type=int,choices=(1,2,3),default=1)
    args = p.parse_args()
    cases(trial_path(args.build),args.jobs)
