"""Verified raw-camera replay through the actual E98 remap + matching RTL.

The grid, two original images, expected rectified eyes and returned depth
words stay in process memory. No capture or label is an input to a build.
"""
import argparse
import hashlib
import os
from pathlib import Path
import re
import subprocess
import time
import zlib
from dev_pixels import WORK,ROOT,get,require,sha,np,cv2
from metric_trial import CODE,trial_path,verify
from row_maps import ROUTES,packets,base,frozen,signature
from row_shield import archive
from geometry_v11 import support_profile


def folder(name):
    require(re.fullmatch(r"lens_(stock|cross[01])_\d{8}_\d{6}_\d{6}",name),"build")
    root=WORK/name
    require(root.resolve()==root,"moved build")
    return root


def sources(first,engine,grid,route):
    parent=verify(first)
    old=get(first/"lock.json")
    new=get(engine/"lock.json")
    require(route in ROUTES and new["route"]==route and engine.name.startswith("lens_"+route+"_"),
            "route")
    require(old["stage"]==new["stage"] and int(new["crc"],16)==zlib.crc32(grid),"module or grid")
    def table(items):
        files={}
        for entry in items:
            path=(ROOT/entry["file"]).resolve()
            require(path.is_relative_to(ROOT) and path.is_file() and path not in files and
                    sha(path)==entry["sha"].lower(),"hash "+path.name)
            files[path]=entry["sha"]
        return files
    a=table(old["entries"])
    b=table(new["entries"])
    here=Path(__file__).parent
    for f in (first/"obj/metric.exe",here/"tb_metric_core.sv",here/"metric_core.cpp",
              here/"build_metric.ps1"):del a[f]
    for f in (engine/"obj/grid.exe",here/"tb_grid_replay.sv",here/"grid_core.cpp",
              here/"build_grid.ps1"):del b[f]
    require(a==b,"E98 RTL sources differ")
    return dict(baseline=parent,lock=sha(engine/"lock.json"),driver=sha(Path(__file__)),
              words=hashlib.sha256(grid).hexdigest(),plan=signature(),support=sha(Path(support_profile.__file__)))


def produce(frames,grid):
    require(len(frames)==8 and all(f.shape==(480,640) and not f.flags.writeable for f in frames),
            "eight sensor pairs")
    lookup=base.indices(grid)
    data=np.empty((8,2,480,640,2),dtype=np.uint8)
    for i,f in enumerate(frames):
        for j,k in enumerate(("raw_left","raw_right")):
            data[i,0,:,:,j]=f[k]
            data[i,1,:,:,j]=base.resample(f[k],lookup[j])
        require(np.array_equal(f["left"],data[i,1,:,:,0]),"reference rays moved")
    return data


def run(engine,grid,data,timeout=2400):
    env=dict(os.environ)
    env["PATH"]=env.get("PG200_MINGW","D:/computer/mingw64/bin")+";"+env["PATH"]
    input_bytes=packets(grid)+data.tobytes()
    start=time.monotonic()
    job=subprocess.run([str(engine/"obj/grid.exe")],input=input_bytes,stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,cwd=engine,env=env,timeout=timeout,
        creationflags=subprocess.CREATE_NO_WINDOW|subprocess.BELOW_NORMAL_PRIORITY_CLASS)
    log=job.stderr.decode("ascii",errors="replace")
    require(job.returncode==0 and log.startswith("GRID installed ack=10"),
            "grid simulation rc "+str(job.returncode)+" "+log[-225:])
    require(len(job.stdout)==8*480*640*CODE.itemsize,"partial depth output")
    records=re.findall(r"PASS frame=(\d+) tx=307200 rx=307200 cycles=(\d+) loc_bad_cycles=(\d+)",log)
    require([int(a) for a,_,_ in records]==list(range(1,9)),"frame mismatch")
    codes=np.frombuffer(job.stdout,CODE).reshape(8,480,640)
    timing=dict(s=round(time.monotonic()-start,3),pixels=8*480*640,cycles=[int(s) for _,s,_ in records],
                loc=[int(x) for _,_,x in records],source=hashlib.sha256(input_bytes).hexdigest(),
                result=hashlib.sha256(job.stdout).hexdigest(),trace=hashlib.sha256(job.stderr).hexdigest())
    return codes,timing


def corrected(frames,grid,engine,*,stock):
    source=produce(frames,grid)
    moved=int(sum(np.count_nonzero(d[1,:,:,1]!=f["right"]) for d,f in zip(source,frames,strict=True)))
    require(not stock or moved==0,"old grid differs from E97")
    values,stats=run(engine,grid,source)
    corrected=[]
    delta=np.zeros(3,dtype=int)
    for v,d,f in zip(values,source,frames,strict=True):
        q,c=v["disp_q"],v["conf"]
        support_profile.verify_support(q,c)
        delta+=[np.count_nonzero(q!=f["disp_q"]),np.count_nonzero((c^f["conf"])&254),
             np.count_nonzero((c&1)!=support_profile.reference(f["disp_q"],f["conf"]))]
        refreshed=f.copy()
        refreshed["right"]=d[1,:,:,1]
        refreshed["disp_q"]=q
        refreshed["conf"]=c
        refreshed.flags.writeable=False
        corrected.append(refreshed)
    require(not stock or not delta.any(),"unexplained E97 drift "+str(delta.tolist()))
    return corrected,dict(stats,changes=delta.tolist(),right_pixels=moved)


def pilot(build,ids):
    cv2.setNumThreads(1)
    first=trial_path(build)
    grid=frozen()["stock"]
    engine=folder(ids)
    initial=sources(first,engine,grid,"stock")
    _,frames,_=next(archive.bursts(archive.session(archive.EARLY),"dev_tune"))
    print("PASS input",initial["lock"],flush=True)
    _,receipt=corrected(frames,grid,engine,stock=True)
    require(sources(first,engine,grid,"stock")==initial,"build changed")
    print("PASS archived camera vs matched RTL",receipt)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("metric")
    p.add_argument("stock")
    options=p.parse_args()
    pilot(options.metric,options.stock)
