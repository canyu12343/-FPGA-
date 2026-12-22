"""E98 *matching core* exercised on rectified synthetic pairs without a floor.

Stage 1 drives only grayscale images and clock/flow-control metadata into RTL.
Keep reusable native Q6 records and fail on any lost, misregistered or stale
pixel. No external photos, no measured dimensions and no held-out data.
"""
import argparse
import os
import re
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from dev_pixels import ROOT, WORK, Path, sha, store, get, require, stamp, np, cv2
from bench_off_floor import make_scene

NEGATIVES = ("print","clipped","moved","single_eye","occluded")
CODE = np.dtype([("disp_q","<u2"),("conf","u1")])


def trial_path(name):
    require(re.fullmatch(r"metric_\d{8}_\d{6}_\d{6}",name),"metric run ID")
    return WORK/name


def verify(build):
    info = get(build/"lock.json")
    files = set()
    for row in info["entries"]:
        path = (ROOT/row["file"]).resolve()
        require(path.is_relative_to(ROOT) and path.is_file() and
                sha(path)==row["sha"].lower(), "changed "+str(path.name))
        files.add(path.name)
    require({"metric.exe","depth_profile.vh","tb_metric_core.sv","metric_core.cpp",
             "stereo_vision_top.v","axial_support_v11.v"}.issubset(files), "missing sources")
    return dict(inputs=sha(build/"lock.json"), driver=sha(Path(__file__)),
                renderer=sha(Path(__file__).with_name("bench_off_floor.py")),
                exposure=sha(Path(__file__).with_name("test_automatic.py")))


def dataset():
    # The invalid-code test is only relevant downstream. Its images are
    # identical to a positive. All remaining controls use actual stereo input.
    for i in range(48):
        yield "independent",i
        if i<4:
            for control in NEGATIVES:
                yield control,i


def make_input(kind,index):
    _,raw,_,_ = make_scene(index,kind)
    return np.stack([raw["left"],raw["right"]],axis=-1)


def drive(build,cache,key):
    start = time.monotonic()
    kind,index = key
    name = f"{kind}_{index:03d}"
    dest = cache/name
    dest.mkdir(exist_ok=False)
    pixels = make_input(kind,index)
    pixels.tofile(dest/"eyes.bin")
    exe = build/"obj/metric.exe"
    env = dict(os.environ)
    if os.name=="nt":
        env["PATH"] = env.get("PG200_MINGW","D:/computer/mingw64/bin")+";"+env["PATH"]
    with (dest/"run.log").open("xb") as log:
        process = subprocess.run([str(exe),"eyes.bin","codes.bin"],cwd=dest,
                    stdout=log,stderr=subprocess.STDOUT,env=env,timeout=1800,
                    creationflags=getattr(subprocess,"BELOW_NORMAL_PRIORITY_CLASS",0))
    text = (dest/"run.log").read_text(errors="replace")
    require(process.returncode==0,name+" "+str(process.returncode)+" "+text[-390:])
    rec = re.findall(r"PASS frame=(\d+) tx=307200 rx=307200 cycles=(\d+) loc_bad_cycles=(\d+)",text)
    require([int(t[0]) for t in rec]==list(range(1,9)),name+" missing frames")
    require((dest/"codes.bin").stat().st_size==8*480*640*CODE.itemsize,"wrong size")
    report = dict(kind=kind,index=index,name=name,second=round(time.monotonic()-start,2),
                  eyes=sha(dest/"eyes.bin"),output=sha(dest/"codes.bin"),log=sha(dest/"run.log"),
                  cycles=[int(t[1]) for t in rec],loc_bad_cycles=[int(t[2]) for t in rec])
    store(dest/"row.json",report)
    return report


def run(build,jobs,smoke):
    cv2.setNumThreads(1)
    signature = verify(build)
    cases = list(dataset())
    if smoke:
        cases = cases[:1]
    cache = build/(("smoke_" if smoke else "full_")+stamp())
    cache.mkdir(exist_ok=False)
    print(cache, len(cases),flush=True)
    store(cache/"lock.json",signature)
    rows = {}
    with ThreadPoolExecutor(max_workers=jobs) as pool, (cache/"progress.log").open("x") as journal:
        tasks = {pool.submit(drive,build,cache,key):key for key in cases}
        try:
            for task in as_completed(tasks):
                row = task.result()
                rows[tasks[task]] = row
                msg = f'{len(rows)}/{len(cases)} {row["name"]} {row["second"]} s {sum(row["loc_bad_cycles"])} bad'
                print(msg,flush=True)
                print(msg,file=journal,flush=True)
        except BaseException:
            for pending in tasks:
                pending.cancel()
            raise
    require(verify(build)==signature,"source changed")
    trial = dict(versions=signature, synthetic=True, rtl=True, board=False, camera=False,
                 calibrated=False, rows=[rows[key] for key in cases])
    print(cache.name,store(cache/"index.json",trial),flush=True)


if __name__=="__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("build")
    parser.add_argument("--smoke",action="store_true")
    parser.add_argument("--jobs",type=int,choices=range(1,5),default=3)
    args = parser.parse_args()
    run(trial_path(args.build),args.jobs,args.smoke)
