"""Static and changed-exposure tests through the synthetic RTL, isolated from live capture."""
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import argparse
import ctypes as ct
import os
import re
import shutil
import threading
import time
from dev_pixels import cv2, sha, stamp, store, get, require
from metric_pairs import trial_path, write, signature
import handling_rig as rig


def lock(build):
    return dict(rtl=signature(build),runner=sha(Path(__file__)),generator=sha(Path(rig.__file__)))


def resolve(build,name):
    require(re.fullmatch(r"handling_\d{8}_\d{6}_\d{6}",name) is not None,"run id")
    folder=build/name
    require(folder.resolve()==folder and get(folder/"lock.json")==lock(build),"mix of sources")
    return folder


def capacity():
    """Avoid starting another render during peak PDS memory use."""
    if os.name!="nt":return
    class Memory(ct.Structure):
        _fields_=[("length",ct.c_uint),("percent",ct.c_uint)]+[(x,ct.c_uint64) for x in
                  ["phys","free","page","commit","virt","vfree","reserved"]]
    state=Memory()
    state.length=ct.sizeof(state)
    limit=time.monotonic()+1800.
    while True:
        require(ct.windll.kernel32.GlobalMemoryStatusEx(ct.byref(state)),"memory query")
        if state.free>=980*2**20 and state.commit>=1280*2**20:return
        require(time.monotonic()<limit,"memory too low")
        time.sleep(3.)


def drive(build,jobs):
    cv2.setNumThreads(1)
    tasks=list(rig.schedule())
    require(shutil.disk_usage(build).free>8*2**30,"insufficient disk")
    key=lock(build)
    folder=build/("handling_"+stamp())
    folder.mkdir()
    store(folder/"lock.json",key)
    print(folder.name,flush=True)
    output={}
    render=threading.Lock()

    def one(task):
        i,part=task
        name=f"case_{i:02d}_{part}"
        with render:
            capacity()
            pixels=rig.sequence(i,part)
        entry=write(build,folder,name,pixels)
        require(not entry["bad_cycles"],"bad metadata on "+name)
        return dict(entry,index=i,part=part)
    with ThreadPoolExecutor(max_workers=jobs) as pool,(folder/"progress.log").open("x") as log:
        work={pool.submit(one,t):t for t in tasks}
        try:
            for job in as_completed(work):
                entry=job.result()
                output[work[job]]=entry
                print(f"{len(output)}/{len(tasks)} {entry['name']} ok",file=log,flush=True)
                if len(output)%16==0:print(len(output),flush=True)
        except BaseException:
            for job in work:job.cancel()
            raise
    require(key==lock(build),"changed core")
    require(len({r["eyes"] for r in output.values()})==len(tasks),"duplicated exposure")
    print("complete",len(output),store(folder/"index.json",dict(rows=[output[t] for t in tasks],
          synthetic=True,real=False,development=True,lock=key)))


if __name__=="__main__":
    cmd=argparse.ArgumentParser()
    cmd.add_argument("build")
    cmd.add_argument("--jobs",type=int,choices=(1,2,3),default=1)
    cmd.add_argument("--check",action="store_true")
    args=cmd.parse_args()
    build=trial_path(args.build)
    if args.check:
        cv2.setNumThreads(1)
        lock(build)
        for i in range(rig.SIZE):
            capacity()
            assert rig.sequence(i,0).shape==(8,480,640,2)
            if i%16==15:print("render",i+1,flush=True)
    else:
        drive(build,args.jobs)
