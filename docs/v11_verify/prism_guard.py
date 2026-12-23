"""Retrospective gate audit of a sealed, failed engineering prediction.

No data are refit. This test deliberately consumes a failed run. It
records a fresh decision table before looking at any reference geometry.
"""
from pathlib import Path
import argparse
import re
from dev_pixels import RESULTS,require,sha,get,store,stamp,np
from handling_trial import resolve,trial_path
import prism_trial as original
import experimental_cases as exp

METHODS=("limited","recovered","agreement")


def policies(a,b):
    # Same bounds on image displacement and range degradation used by
    # prism_trial.adjust for refinement of existing hypotheses.
    if "dims" in b:
        report=b["diagnostic"]
        if not (report["shift_px"]<6. and report["gain"]<=.045):
            b=dict(reason="outside_local_basin")
    recovered=a if "dims" in a else b
    if "dims" in a and "dims" in b:
        factor=np.array(a["dims"]+[a["rig_range_mm"]])/np.array(b["dims"]+[b["rig_range_mm"]])
        # Same 8 percent trust region as cells_trial.
        if np.max(np.abs(np.log(factor)))<np.log(1.08):
            return b,recovered,a
    return b,recovered,dict(reason="no_agreement")


def main(folder,source,checksum):
    require(re.fullmatch(r"stress_pixel_prism_\d{8}_\d{6}_\d{6}\.json",source),"source id")
    file=RESULTS/source
    require(file.resolve()==file and sha(file)==checksum,"source hash")
    data=get(file)
    require(data["synthetic"] and not data["camera"] and data["methods"]==list(original.METHODS)
            and data["versions"]==exp.source(folder,original.files()),"wrong run")
    scripts=[Path(__file__),*original.files()]
    lock=exp.source(folder,scripts)
    rows=[]
    for r in data["rows"]:
        # Preserve all input identifiers and the cost of running all original models.
        values=policies(r["review"],r["step_render"])
        rows.append(dict(input=r["input"],ms=r["ms"],**dict(zip(METHODS,values,strict=True))))
    output=RESULTS/("stress_prism_gate_"+stamp()+".json")
    require(lock==exp.source(folder,scripts),"source changed")
    sig=store(output,dict(versions=lock,methods=list(METHODS),original=checksum,rows=rows,
              synthetic=True,camera=False,retrospective=True))
    print(output.name,sig,flush=True)
    exp.score(folder,scripts,output,sig,METHODS)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--rtl",nargs=2,required=True)
    p.add_argument("source")
    p.add_argument("checksum")
    args=p.parse_args()
    main(resolve(trial_path(args.rtl[0]),args.rtl[1]),args.source,args.checksum)
