"""Controlled vertical registration test. Leaves native codes untouched."""
import argparse
from pathlib import Path
from dev_pixels import RESULTS,sha,stamp,get,store,np,cv2,require
from metric_trial import trial_path,verify,CODE
from metric_pairs import write
from metric_phase import pair,details

PREVIOUS = "metric_phase_20261223_030820_451120.json"
DIGEST = "3d42e9adaeda1392811369b765f50e4bf3f6fbd2bbfafb67bcf2ff3cd4900e88"


def report(codes,truth,other):
    profile = []
    for j,(a,b) in enumerate(zip(codes,other)):
        d = np.broadcast_to(truth[j][:,None],a.shape)
        values = []
        for p in (a,b):
            m = ((p["conf"]&210)==194)&(p["disp_q"]>0)&(p["disp_q"]<6144)
            m[:48] = m[-48:] = False
            m[:,:108] = m[:,-24:] = False
            values.append(m)
        selected = values[0]&values[1]
        row = dict(frame=j,n=int(selected.sum()),individual=[int(m.sum()) for m in values])
        for g,k in ((a,"aligned"),(b,"shifted")):
            err = np.abs(g["disp_q"].astype("i")-d)[selected]/64.
            row[k] = dict(mae_px=float(err.mean()),p90_px=float(np.percentile(err,90)),
                          gt_1=int((err>1.).sum()))
        profile.append(row)
    means = [sum(v[k]["mae_px"]*v["n"] for v in profile)/sum(v["n"] for v in profile)
             for k in ("aligned","shifted")]
    return profile,means


def run(build):
    cv2.setNumThreads(1)
    root = RESULTS/PREVIOUS
    require(sha(root)==DIGEST,"changed control")
    prior = get(root)
    source = verify(build)
    require(source==prior["rtl"] and prior["wave"]==sha(Path(__file__).with_name("metric_phase.py")),
            "different RTL or wave")
    original = build/prior["run"]/"vertical"
    require(all(sha(original/(k+".bin"))==prior["groups"]["vertical"][k] for k in ("eyes","codes")),
            "changed vertical data")
    data = np.fromfile(original/"eyes.bin","u1").reshape(8,480,640,2)
    other = np.fromfile(original/"codes.bin",CODE).reshape(8,480,640)
    eyes,truth = zip(*(pair("nominal",i) for i in range(8)))
    require(np.array_equal(np.stack(eyes)[...,0],data[...,0]),"left eye differed")
    location = build/("vertical_"+stamp())
    location.mkdir()
    print(location,flush=True)
    record = write(build,location,"aligned",np.stack(eyes))
    codes = np.fromfile(location/"aligned/codes.bin",CODE).reshape(8,480,640)
    for g,d in zip(codes,truth):
        details(g,d)
    frames,mean = report(codes,truth,other)
    require(source==verify(build),"sources changed")
    out = RESULTS/("paired_y_"+stamp()+".json")
    print(out.name,store(out,dict(rtl=source,prior=DIGEST,inputs=record,frames=frames,
                     means=mean,synthetic=True,physical=False,displacement_px=.45,
                     generator=sha(Path(__file__)))))
    print("common",sum(v["n"] for v in frames),mean,flush=True)


if __name__=="__main__":
    p = argparse.ArgumentParser()
    p.add_argument("build")
    run(trial_path(p.parse_args().build))
