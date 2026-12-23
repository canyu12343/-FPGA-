"""Line-integral development benchmark. Surface count and visibility retained."""
import argparse
from pathlib import Path
from dev_pixels import require
from geometry_v11 import measure
from geometry_v11.optics import native
from geometry_v11.quality import solid_evidence,visibility
from handling_trial import trial_path,resolve
import development_bench as dev
import experimental_cases as exp
import branch_trial
import warp_trial as base
import endpoints
import line_integral as line
from branch_trial import br

TITLE="line_integral"
METHODS=("review","integral","angular")


def files():
    return [Path(__file__),Path(endpoints.__file__),Path(line.__file__),*branch_trial.files(),*base.files()]


def solve(frames,cam,prior=None):
    result={}
    try:
        _,ref,ev,c=base.initialize(frames,cam,prior)
        result["review"]=ref
        try:
            pose,stats=line.adjust(c,ev,ref)
            solid_evidence.check(pose,cam,ev.eyes,ev.observed)
            visibility.check(frames,cam,pose)
            result["integral"]=dict(pose,diagnostic=dict(applied=True,**stats))
        except measure.NUMERIC as exc:
            result["integral"]=dict(ref,diagnostic=dict(applied=False,error=str(exc)[:75]))
    except measure.NUMERIC as exc:
        result.update(dict.fromkeys(METHODS[:2],dict(reason=str(exc)[:75])))
    report={}
    try:
        c,ev,order=br.read(frames,cam)
        strength,entry,scan,k,bound=order[0]
        raw=scan.pose(c,k)
        report.update(edges=scan.edges.tolist(),bottom=float(scan.foot_signal[k]),
                      upper=float(scan.roof_signal[k]),depth=float(scan.q[k]))
        pos,stats=line.adjust(c,ev,raw)
        report.update(stats,observations=entry.disparity.tolist())
        report["stereo"]=endpoints.check(pos,entry.disparity)
        report["junction"]=endpoints.follow(ev.eyes,pos,cam)
        cols=br.uprights.accumulate(c,*ev.observed)
        proof=br.upright_search.validate(frames,c,ev,cols,pos)
        report.update(gain=proof["flat"]["gain_px"])
        result["angular"]=dict(pos,diagnostic=report)
    except measure.NUMERIC as exc:
        result["angular"]=dict(reason=str(exc)[:75],diagnostic=report)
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
