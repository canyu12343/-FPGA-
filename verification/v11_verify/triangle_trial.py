"""Independent contact solution. Pure geometry, development pixels only."""
import argparse
from pathlib import Path
from dev_pixels import require
from geometry_v11 import measure
from geometry_v11.optics import native
from geometry_v11.quality import visibility
from handling_trial import trial_path,resolve
import development_bench as dev
import experimental_cases as exp
import branch_trial
import contact_triangle as model

TITLE="contact_triangle"
METHODS=("support","fusion")


def files():
    return [Path(__file__),Path(model.__file__),Path(model.lines.__file__),
            Path(model.endpoints.__file__),Path(visibility.__file__),*branch_trial.files()]


def solve(frames,cam,prior=None):
    report={}
    try:
        c,ev,order=model.start.read(frames,cam)
        state=model.initialize(c,ev,order,report)
        fusion=model.patch_depth(c,ev,state,report)
    except measure.NUMERIC as exc:
        return {name:dict(reason=str(exc)[:75],diagnostic=report) for name in METHODS}
    outputs={}
    for name,d in zip(METHODS,(state[-1],fusion),strict=True):
        diag=report.copy()
        trial=state.copy()
        trial[-1]=d
        try:
            shape=model.cuboid(c,trial)
            diag.update(candidate=shape["dims"],range_mm=shape["rig_range_mm"])
            model.prove(frames,c,ev,trial,diag,shape)
            result=shape
        except measure.NUMERIC as exc:
            result=dict(reason=str(exc)[:75])
        outputs[name]=dict(result,diagnostic=diag)
    return outputs


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--rtl",nargs=2)
    args=parser.parse_args()
    require(native.connect(),"native")
    if args.rtl:
        folder=resolve(trial_path(args.rtl[0]),args.rtl[1])
        exp.score(folder,files(),*exp.run(folder,TITLE,METHODS,solve,files()),METHODS)
    else:
        name=dev.predict(TITLE,METHODS,solve,files())
        dev.score(TITLE,METHODS,name,files())
