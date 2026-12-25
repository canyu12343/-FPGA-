"""Run the contact fixture through the same sealed D96 and XYZ8 executables."""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import threading
import re
import shutil
from dev_pixels import require, np, cv2, sha, stamp, store, get
import upright_contact as rig
import upright_trial as base


def inputs(index):
    s = rig.plan(index)
    rng = np.random.default_rng(906070+index)
    burst = np.empty((8,rig.H,rig.W,2),"u1")
    for eye in (0,1):
        view = rig.render(s,eye)
        for i in range(8):
            noisy = view*((1.-.11*eye)*rng.uniform(.978,1.022))+8.*eye
            burst[i,:,:,eye] = np.clip(np.rint(noisy+rng.normal(0.,1.67,view.shape)),0,255.).astype("u1")
    return burst


def version(build,assembly):
    return dict(original=base.version(build,assembly),assembly=assembly,fixture=sha(Path(rig.__file__)),
                driver=sha(Path(__file__)),textures=sha(Path(rig.fetch.__code__.co_filename)))


def solve(build,assembly,workers):
    initial=version(build,assembly)
    require(shutil.disk_usage(build).free>6*2**30,"free space")
    path=build/("contact_"+stamp())
    path.mkdir()
    print("BEGIN",path.name,flush=True)
    cv2.setNumThreads(1)
    store(path/"source.json",initial)
    lock=threading.Lock()
    results={}
    def job(index):
        with lock:
            base.capacity()
            eyes=inputs(index)
        return base.one(build,assembly,path,index,eyes)
    with ThreadPoolExecutor(workers) as pool,(path/"progress.log").open("x") as log:
        tickets=[pool.submit(job,i) for i in range(rig.TOTAL)]
        try:
            for future in as_completed(tickets):
                result=future.result()
                results[result["index"]]=result
                print(len(results),result["name"],"PASS",file=log,flush=True)
                print("contact",len(results),flush=True)
        except BaseException:
            for f in tickets:f.cancel()
            raise
    require(version(build,assembly)==initial and set(results)==set(range(rig.TOTAL)) and
            len({v["eyes"] for v in results.values()})==rig.TOTAL,"roster")
    digest=store(path/"index.json",dict(software=initial,data=[results[i] for i in range(rig.TOTAL)],
                physical=False,development=True,synthetic=True))
    print("PASS",path.name,digest,flush=True)


def source(build,run,digest):
    require(re.fullmatch(r"contact_\d{8}_\d{6}_\d{6}",run),"run")
    folder=build/run
    require(folder.resolve()==folder and sha(folder/"index.json")==digest,"receipt")
    index=get(folder/"index.json")
    require(index["development"] and index["synthetic"] and not index["physical"] and
        index["software"]==version(build,index["software"]["assembly"]) and
        [v["index"] for v in index["data"]]==list(range(rig.TOTAL)),"drift")
    return folder,index["data"]


if __name__=="__main__":
    arg=argparse.ArgumentParser()
    arg.add_argument("build")
    arg.add_argument("assembly")
    arg.add_argument("--jobs",type=int,choices=(1,2),default=1)
    args=arg.parse_args()
    solve(base.trial_path(args.build),args.assembly,args.jobs)
