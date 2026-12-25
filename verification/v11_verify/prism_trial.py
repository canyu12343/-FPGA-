"""Two independent initializations for the forward optical model.

Run the standard and new algorithms in one immutable evaluation. Reference
boxes, annotations, frame identifiers and scenario labels cannot be supplied
to any update. A failed refinement preserves the original, visibly marked.
"""
import argparse
from pathlib import Path
from dev_pixels import np,require
from geometry_v11 import measure
from geometry_v11.panels import need
from geometry_v11.optics import native
from geometry_v11.quality import solid_evidence,visibility
from handling_trial import trial_path,resolve
import development_bench as dev
import experimental_cases as exp
import branch_trial
import warp_trial as base
from branch_trial import br
import endpoints
import pixel_prism as prism

TITLE="pixel_prism"
METHODS=("review","optical","step_render")


def files():
    return [Path(__file__),Path(prism.__file__),Path(prism.lines.__file__),
            Path(prism.bundle.__file__),Path(endpoints.__file__),
            *branch_trial.files(),*base.files()]


def adjust(c,ev,seed,detail,local):
    first=np.asarray(seed["corners"],float)
    problem=prism.Objective(c,ev,first)
    pose,report=problem.solution()
    detail.update(report)
    need(report["steps"]>0,"no_gain")
    if local:
        ratio=np.asarray(pose["dims"])/np.asarray(seed["dims"])
        need(max(abs(np.log(ratio)))<=np.log(1.12) and report["shift_px"]<6.,
             "local_basin")
        need(report["gain"]<=.045,"worse_range")
    need(report["final_px"]<.28,"poor_range")
    pose["method"]=seed["method"]
    return pose


def solve(frames,cam,prior=None):
    result={}
    try:
        _,ref,ev,c=base.initialize(frames,cam,prior)
        result["review"]=ref
        notes={}
        try:
            pose=adjust(c,ev,ref,notes,True)
            solid_evidence.check(pose,cam,ev.eyes,ev.observed)
            visibility.check(frames,cam,pose)
            result["optical"]=dict(pose,diagnostic=dict(notes,applied=True))
        except measure.NUMERIC as exc:
            result["optical"]=dict(ref,diagnostic=dict(notes,applied=False,error=str(exc)[:75]))
    except measure.NUMERIC as exc:
        result.update(dict.fromkeys(METHODS[:2],dict(reason=str(exc)[:75])))
    report={}
    try:
        c,ev,order=br.read(frames,cam)
        strength,entry,scan,k,bound=order[0]
        raw=scan.pose(c,k)
        report.update(edges=scan.edges.tolist(),bottom=float(scan.foot_signal[k]),
                      upper=float(scan.roof_signal[k]),depth=float(scan.q[k]))
        pos=adjust(c,ev,raw,report,False)
        report["stereo"]=endpoints.check(pos,entry.disparity)
        report["junction"]=endpoints.follow(ev.eyes,pos,cam)
        cols=br.uprights.accumulate(c,*ev.observed)
        proof=br.upright_search.validate(frames,c,ev,cols,pos)
        report.update(gain_px=proof["flat"]["gain_px"])
        result["step_render"]=dict(pos,diagnostic=report)
    except measure.NUMERIC as exc:
        result["step_render"]=dict(reason=str(exc)[:75],diagnostic=report)
    return result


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
