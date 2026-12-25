"""Predeclared comparison of locally varying luma and rotation permissions."""
import argparse
from pathlib import Path
from dev_pixels import require,np
from geometry_v11 import measure
from geometry_v11.panels import need
from geometry_v11.optics import native
from geometry_v11.quality import solid_evidence,visibility
from handling_trial import trial_path,resolve
import development_bench as dev
import experimental_cases as exp
import warp_trial as base
import facet_cells as cells

TITLE="facet_cells"
METHODS=("review","sides","hinge","free")


def files():
    return [Path(__file__),*(Path(k.__file__) for k in
             (cells,cells.image,cells.lines,cells.image.bundle)),*base.files()]


def adjust(frames,c,ev,ref,method,notes):
    v=np.asarray(ref["corners"],float)
    task=cells.LocalImage(c,ev,v,method)
    result,details=task.solution()
    notes.update(details)
    need(details["steps"]>0,"no_motion")
    ratio=np.asarray(result["dims"])/np.asarray(ref["dims"])
    need(np.max(np.abs(np.log(ratio)))<np.log(1.08) and details["shift_px"]<4.,"out_of_range")
    need(details["gain"]<=.045 and details["final_px"]<.28,"insufficient_range")
    result["method"]=ref["method"]
    solid_evidence.check(result,c.cam,ev.eyes,ev.observed)
    visibility.check(frames,c.cam,result)
    return result


def solve(frames,cam,prior=None):
    try:
        _,ref,ev,c=base.initialize(frames,cam,prior)
    except measure.NUMERIC as e:
        return dict.fromkeys(METHODS,dict(reason=str(e)[:70]))
    outputs={"review":ref}
    for tag in METHODS[1:]:
        diagnostic={}
        try:
            pose=adjust(frames,c,ev,ref,tag,diagnostic)
            outputs[tag]=dict(pose,diagnostic=dict(diagnostic,applied=True))
        except measure.NUMERIC as e:
            outputs[tag]=dict(ref,diagnostic=dict(diagnostic,applied=False,error=str(e)[:75]))
    return outputs


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--rtl",nargs=2)
    args=p.parse_args()
    require(native.connect(),"native")
    if args.rtl:
        folder=resolve(trial_path(args.rtl[0]),args.rtl[1])
        exp.score(folder,files(),*exp.run(folder,TITLE,METHODS,solve,files()),METHODS)
    else:
        path=dev.predict(TITLE,METHODS,solve,files())
        dev.score(TITLE,METHODS,path,files())
