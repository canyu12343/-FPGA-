"""Cold E98 optical ablations from auditable E97 inputs.

Only the original pre-approved 27 development bursts are accepted. The
fixed calibration, initial and adjusted grids were sealed separately.
Each run evaluates just one predeclared hardware configuration. All real
pixels, disparity codes and right-grid tables live only in memory.
"""
import argparse
from pathlib import Path
import re
import time
from dev_pixels import np,cv2,WORK,get,sha,stamp,store,require
from udp_contest_v9 import reliable
from geometry_v11.studio import inspection
from geometry_v11.optics import native
from geometry_v11.quality import contact_check
import development_bench as dev
import warp_trial
import grid_stream as gs
from handling_trial import capacity
from row_shield import archive
from row_maps import ROUTES,frozen,base


def dependencies():
    return [Path(__file__),Path(gs.__file__),Path(inspection.__file__),Path(contact_check.__file__),
             *warp_trial.files()]


def locked(original,driver,route,grid):
    return dict(software=dev.versions(dependencies()),method=route,engine=driver.name,
                signal=gs.sources(original,driver,grid,route),development_only=True,
                accuracy_verified=False,blind_opened=False)


def calibration(route):
    require(route in ROUTES,"unknown optical variant")
    cam=frozen()[route]
    _,examples=base.previous()
    roster={row["ref"]:row["session"] for row in examples
        if route=="stock" or ROUTES[row["session"]+1]==route}
    require(len(roster)==dict(stock=27,cross0=14,cross1=13)[route],"development split")
    return cam,roster


def path(name):
    require(re.fullmatch(r"optical_(stock|cross[01])_\d{8}_\d{6}_\d{6}",name),"receipt path")
    dst=WORK/name
    require(dst.resolve()==dst,"receipt directory")
    return dst


def item(record,key,digest,lock):
    require(record["source"]==lock and record["group"]==key and record["input"]==digest and
            record["evidence"]["pixels"]==8*480*640,"changed inputs")
    return record


def measure(frames,cam):
    require(all(not x.flags.writeable for x in frames),"mutable eyes")
    start=time.perf_counter()
    model,proof=inspection.reconstruct(frames,cam)
    elapsed=1.e3*(time.perf_counter()-start)
    require(proof["accelerated"] and not proof["used_reference"],"solver")
    result=model if model is not None else dict(reason=proof["combined"])
    dev.check(result,cam)
    return result,elapsed


def stability(frames):
    # Native temporal repeatability counts only pixels with all 8 original
    # confidence votes. Consistency alone is never evidence of accuracy.
    q=np.stack([x["disp_q"] for x in frames])
    c=np.stack([x["conf"] for x in frames])
    ok=reliable(q,c)
    all8=ok.all(0)
    common=q[:,all8].astype("i4")
    span=common.max(0)-common.min(0)
    return dict(native=int(ok.sum()),all8=int(all8.sum()),axes=int((c&1).sum()),
             quarter=int((span<=16).sum()),one=int((span>64).sum()),
             lower=int(ok[:,240:].sum()))


def verify_one(stage,folder,route,base,grid):
    return locked(stage,folder,route,grid)==base


def inputs(route):
    for index,name in enumerate((archive.EARLY,archive.SESSION)):
        if route not in ("stock",ROUTES[index+1]):continue
        for kind in ("dev_tune","empty_ref"):
            for key,frames,cam in archive.bursts(archive.session(name),kind):
                yield key,frames,cam,index


def replay(main,trial,mode,prior=None):
    cv2.setNumThreads(1)
    require(native.connect(),"evidence engine")
    source=gs.trial_path(main)
    driver=gs.folder(trial)
    grid,approved=calibration(mode)
    config=locked(source,driver,mode,grid)
    box=path(prior or "optical_"+mode+"_"+stamp())
    if not prior:box.mkdir()
    require(box.name.startswith("optical_"+mode+"_"),"wrong trial")
    print(box.name,"groups",len(approved),flush=True)
    lock=store(box/"sources.json",config,check=True)
    require(sha(dev.path(dev.JOINT_PRED))==dev.JOINT_SHA,"unverified roster")
    register=get(dev.path(dev.JOINT_PRED))
    require(len(register["rows"])==27 and register["development_only"] and
            not register["blind_opened"] and register["source"]==dev.jp.versions(),"split authority")
    start=time.monotonic()
    sealed={}
    for key,frames,cam,index in inputs(mode):
        require(approved.get(key)==index and key not in sealed and re.fullmatch("[0-9a-f]{64}",key),
                "other session or duplicate burst")
        digest=dev.jp.previous.first.data_hash(frames)
        require(register["rows"][key]["sensor_sha256"]==digest,"unapproved burst")
        out=box/(key+".json")
        if not out.exists():
            capacity()
            require(verify_one(source,driver,mode,config,grid),"before")
            cold,evidence=gs.corrected(frames,grid,driver,stock=(mode=="stock"))
            predicted,ms=measure(cold,cam)
            require(verify_one(source,driver,mode,config,grid) and
                    dev.jp.previous.first.data_hash(frames)==digest,"after")
            data=dict(source=lock,group=key,input=digest,result=predicted,ms=ms,
                      evidence=evidence,stability=stability(cold))
            store(out,data)
        code=sha(out)
        data=item(get(out),key,digest,lock)
        dev.check(data["result"],cam)
        require(out.resolve()==out and sha(out)==code,"receipt changed")
        sealed[key]=code
        print(len(sealed),mode,round(time.monotonic()-start,1),data["evidence"]["changes"],
                  data["result"].get("reason","geometry"),flush=True)
    require(approved.keys()==sealed.keys() and verify_one(source,driver,mode,config,grid),"incomplete")
    print("SEALED",box.name,store(box/"run.json",dict(sources=lock,items=sealed),check=True),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("metric")
    p.add_argument("trial")
    p.add_argument("mode",choices=ROUTES)
    p.add_argument("--resume")
    cfg=p.parse_args()
    replay(cfg.metric,cfg.trial,cfg.mode,cfg.resume)
