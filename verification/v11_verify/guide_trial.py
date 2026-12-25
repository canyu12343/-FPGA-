"""Reacquire pixels automatically nominated by the existing estimator.

No simulated operator and no reference corners. The console records the
cost of using an existing projection as if the user clicked integer pixels,
then independently perturbs those clicks to assess stability. A failure of
the original model is a failure of both proxy runs. No defaults are changed.
"""
import argparse
from pathlib import Path
from dev_pixels import np,require
from geometry_v11 import measure
from geometry_v11.optics import native
from geometry_v11.studio import guide_rays as rays,guide_corner as guide
import development_bench as dev
import experimental_cases as exp
from handling_trial import trial_path,resolve
import warp_trial as base

TITLE="junction_proxy"
METHODS=("review","nearest","moved")


def files():
    return [Path(__file__),Path(rays.__file__),Path(guide.__file__),Path(guide.silhouette.__file__),
            Path(base.__file__),*base.files()]


def solve(frames,cam,prior=None):
    try:
        _,obj,e,c=base.initialize(frames,cam,prior)
    except measure.NUMERIC as exc:
        return dict.fromkeys(METHODS,dict(reason=str(exc)[:64]))
    out={"review":obj}
    try:
        p=np.rint(rays.suggest(np.asarray(obj["corners"]),cam))
    except measure.NUMERIC as exc:
        out.update(dict.fromkeys(METHODS[1:],dict(reason=str(exc)[:64])))
        return out
    step=np.asarray([[2.,-1.],[-1.,2.],[1.,1.],[-2.,-1.]])
    for k,mark in zip(METHODS[1:],(p,p+step),strict=True):
        diag={}
        try:
            ans=guide.compute(frames,c,e,mark,diag)
        except measure.NUMERIC as exc:
            ans=dict(reason=str(exc)[:67])
        out[k]=dict(ans,diagnostic=diag)
    return out


if __name__=="__main__":
    pl=argparse.ArgumentParser()
    pl.add_argument("--rtl",nargs=2)
    args=pl.parse_args()
    require(native.connect(),"native evidence")
    if args.rtl:
        folder=resolve(trial_path(args.rtl[0]),args.rtl[1])
        exp.score(folder,files(),*exp.run(folder,TITLE,METHODS,solve,files()),METHODS)
    else:
        name=dev.predict(TITLE,METHODS,solve,files())
        dev.score(TITLE,METHODS,name,files())
