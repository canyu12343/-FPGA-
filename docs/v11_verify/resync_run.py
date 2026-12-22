"""Repeat the E96 full RGB565 pin tests with a fresh, isolated E97 image."""
from resync_build import check,WORK,fixed
from resync_stage import run_dir,PDS,payload,get
from geometry_v11 import recovery_profile as boundary
from bus_gate import SIM_RUN
from bus_verify import check as earlier,inputs as control,fixture,mi,signature,SCENES,os,np,subprocess
from dev_pixels import store,sha,stamp,require,Path
from dvp_run import TV as original_trials
import argparse,re,time

# Also check a missing first row and a row within the remap lookahead.
TV=original_trials+((197,9117,6,0),(-358,2368,6,9))


def frames(d):
    ancestry=[d]
    for k in ("resync","preview","bus","light","scene"):
        ancestry.append(PDS/get(ancestry[-1]/(k+".json"))["parent"])
    return boundary.FrameGeometry(*(get(p/"src/depth_profile.json") for p in ancestry))


def vectors(key,setting):
    work,exe,meta=check(key)
    board=run_dir(meta["run"])
    fmt=frames(board)
    prop=get(board/"src/depth_profile.json")
    grid=payload(board,prop)
    ref,base,v,origin,_=control(*earlier(SIM_RUN),False)
    require(grid==base and prop["swap"]==0 and fmt.wire.epoch==97 and ref.wire.epoch==95,"grid or swap")
    raw=np.stack([fixture.canvas(v,name) for name in SCENES])
    require(raw.shape==(len(SCENES),480,640,2) and raw.dtype==np.uint8,"VGA input")
    recipe=dict(synthetic=True,physical=False,board=meta["run"],version=sha(work/"manifest.json"),
                control=origin,exe=sha(exe),key=key,sources={p.name:sha(p) for p in (
                   Path(__file__),Path(boundary.__file__),Path(fixture.__file__))},
                grid=signature(grid),profile=prop["resync_sha256"],setting=setting,
                vector=list(TV[setting]),count=len(SCENES),sha=signature(raw.tobytes()))
    return exe,work,fmt,grid,raw,recipe


def run(key,setting):
    exe,cwd,_,_,raw,recipe=vectors(key,setting)
    folder=WORK/("recovery_stream_"+stamp())
    folder.mkdir(exist_ok=False)
    store(folder/"input.json",recipe)
    print(folder.name,flush=True)
    skew,phase,fault,row=TV[setting]
    env=dict(os.environ,PATH="D:/computer/mingw64/bin;"+os.environ["PATH"])
    t=time.perf_counter()
    with (folder/"trace.txt").open("xb") as audit,(folder/"ethernet.bin").open("xb") as packets:
        record=subprocess.run([exe,str(skew),str(len(raw)),str(phase),str(fault),str(row)],
                    input=raw.tobytes(),stdout=packets,stderr=audit,env=env,cwd=cwd,timeout=2800)
    event=dict(code=record.returncode,log=fixed(folder/"trace.txt"),
               output=fixed(folder/"ethernet.bin"),seconds=time.perf_counter()-t)
    print("RESULT",store(folder/"outcome.json",event),flush=True)
    print((folder/"trace.txt").read_text("ascii")[-640:])
    require(not record.returncode,"DVP simulation rejected")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("binary")
    p.add_argument("setting",choices=range(len(TV)),type=int)
    a=p.parse_args()
    run(a.binary,a.setting)
