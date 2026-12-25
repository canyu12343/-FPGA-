"""New poses of the same physical prisms in the labelled engineering rig.

Exposure 0 is the original eight-frame sequence from handling_trial. Two
other, independently exposed orientations of each positive are generated
here. Material coordinates, centre, support, intrinsics, dimensions and
vertical rectification residual are unchanged. No field data or blind files.
"""
from concurrent.futures import ThreadPoolExecutor,as_completed
import argparse,re,shutil,threading
from pathlib import Path
from dev_pixels import cv2,np,get,sha,stamp,store,require
import handling_trial as ht
from handling_trial import trial_path,rig,capacity,write


def view(i,part):
    require(0<=i<rig.N and part in (0,1,2),"pose")
    a=rig.world(i)
    if not part:return a
    rng=np.random.default_rng(47009103+i*7+part)
    # Choose two complementary presentations. The fit never gets an angle,
    # the direction of motion or the original size, even for these trials.
    magnitude=(20. if part==1 else 68.)+rng.uniform(-5.,5.)
    sign=np.sign(a["yaw"])*(-1. if part==1 else 1.)
    t=np.deg2rad(magnitude*sign)
    r,f=a["right"],a["forward"]
    length,width,height=a["dimensions"]
    axes=np.stack((height*a["up"],length*(np.cos(t)*r+np.sin(t)*f),
                   width*(-np.sin(t)*r+np.cos(t)*f)))
    return dict(a,axes=axes,yaw=float(np.rad2deg(t)),position=a["center"]-.5*axes.sum(0))


def render(i,part):
    a=view(i,part)
    frames=np.empty((8,rig.H,rig.W,2),"u1")
    rng=np.random.default_rng(8931335+17*i+part)
    first=rig.world(i)
    require(np.allclose(a["dimensions"],first["dimensions"]) and
            np.allclose(a["center"],first["center"]) and
            np.allclose(np.linalg.norm(a["axes"],axis=1),np.roll(a["dimensions"],1)),
            "not the same item")
    gain=a["light"]*rng.uniform(.993,1.007,8)
    for eye in (0,1):
        image,mask=rig.render(a,eye)
        y,x=np.nonzero(mask)
        require(min(x.min(),rig.W-1-x.max(),y.min(),rig.H-1-y.max())>=7,f"cropped {i} {part}")
        for j in range(8):
            mono=image*gain[j]*(1.-.046*eye)+6.*eye+rng.normal(0.,1.7,image.shape)
            frames[j,:,:,eye]=np.clip(np.rint(mono),0.,255.).astype("u1")
    return frames


def lock(directory):
    return dict(generator=sha(Path(__file__)),source=directory.name,
                ledger=sha(directory/"index.json"),original=ht.lock(directory.parent))


def resolve(directory,run):
    require(re.fullmatch(r"turns_\d{8}_\d{6}_\d{6}",run),"matrix")
    folder=directory.parent/run
    require(folder.resolve()==folder and get(folder/"lock.json")==lock(directory),"matrix versions")
    return folder


def drive(directory,jobs,check):
    cv2.setNumThreads(1)
    tasks=[(i,part) for i in range(rig.N) for part in (1,2)]
    key=lock(directory)
    require(shutil.disk_usage(directory).free>8*2**30,"disk space")
    if check:
        for i,part in tasks:
            capacity()
            render(i,part)
        print("PASS both eyes",len(tasks),"new poses")
        return
    output=directory.parent/("turns_"+stamp())
    output.mkdir()
    print(output.name,flush=True)
    store(output/"lock.json",key)
    mutex=threading.Lock()
    entries={}
    def run(task):
        i,part=task
        with mutex:
            capacity()
            images=render(i,part)
        record=write(directory.parent,output,f"case_{i:02d}_{part}",images)
        require(record["bad_cycles"]==0,"timing error")
        return dict(record,index=i,part=part)
    with ThreadPoolExecutor(max_workers=jobs) as pool,(output/"progress.log").open("x") as f:
        work={pool.submit(run,t):t for t in tasks}
        try:
            for job in as_completed(work):
                item=job.result()
                entries[work[job]]=item
                print(f"{len(entries)}/{len(tasks)} {item['name']} PASS",file=f,flush=True)
                if len(entries)%10==0:print(len(entries),flush=True)
        except BaseException:
            for future in work:future.cancel()
            raise
    require(key==lock(directory) and len({e["eyes"] for e in entries.values()})==len(tasks),
            "changed sources or repeated exposure")
    out=dict(lock=key,synthetic=True,real=False,development=True,rows=[entries[t] for t in tasks])
    print("PASS",len(entries),store(output/"index.json",out))


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("build")
    cli.add_argument("original")
    cli.add_argument("--check",action="store_true")
    cli.add_argument("--jobs",type=int,choices=[1,2],default=1)
    args=cli.parse_args()
    drive(ht.resolve(trial_path(args.build),args.original),args.jobs,args.check)
