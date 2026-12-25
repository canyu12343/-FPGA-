"""Evaluate direct two-eye orientation on approved development views and RTL."""
import argparse
from pathlib import Path
from dev_pixels import require
from geometry_v11 import measure
from geometry_v11.optics import native,bootstrap
from geometry_v11.quality import plane_warp as pw,solid_evidence,slabs,visibility,static_review
from handling_trial import trial_path,resolve
import development_bench as dev
import experimental_cases as exp
import static_review_score

TITLE="plane_warp"
METHODS=("review","corner","intercepts","rotate")


def files():
    return [Path(__file__),Path(pw.__file__),Path(solid_evidence.__file__),
            *static_review_score.files()]


def initialize(frames,cam,prior):
    if prior is None:
        start=bootstrap.initialize(frames,cam)
        prior,ev,c=start.result,start.evidence,start.chart
    else:
        ev=native.Evidence(frames)
        f=prior["floor"]
        if "normal" not in f:raise ValueError(f["reason"])
        c=native.Chart((f["normal"],f["height_mm"]),cam)
    a=prior["unassisted"]
    if "dims" not in a:raise ValueError(a["reason"])
    solid_evidence.check(a,cam,ev.eyes,ev.observed)
    ref=static_review.solve(frames,cam,prior["floor"],a)
    solid_evidence.outside(ref,cam,ev.observed)
    return a,ref,ev,c


def solve(frames,cam,prior=None):
    try:
        initial,ref,ev,c=initialize(frames,cam,prior)
    except measure.NUMERIC as e:
        return dict.fromkeys(METHODS,dict(reason=str(e)[:70]))
    out=dict(review=ref)
    try:
        sys=slabs.preparation(c,ev.eyes,*ev.observed,initial,photometry=False)
        dom=pw.prepare(pw.pg.Pose.read(ref["corners"],cam),ev.eyes,ev.observed)
    except measure.NUMERIC as e:
        out.update(dict.fromkeys(METHODS[1:],dict(ref,diagnostic=dict(applied=False,reason=str(e)[:70]))))
        return out
    cache={}
    for name in METHODS[1:]:
        free=name=="intercepts"
        try:
            if free not in cache:cache[free]=pw.turn(dom,free)
            box=pw.realize(sys,dom,free=free,anchor=name!="rotate",estimate=cache[free])
            visibility.check(frames,cam,box)
            solid_evidence.check(box,cam,ev.eyes,ev.observed)
            out[name]=box
        except measure.NUMERIC as exc:
            out[name]=dict(ref,diagnostic=dict(applied=False,reason=str(exc)[:70]))
    return out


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
