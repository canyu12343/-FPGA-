"""Two-view angular contact solution on approved shots or the procedural RTL matrix."""
import argparse
from pathlib import Path
from dev_pixels import require
from geometry_v11 import measure
from geometry_v11.optics import native
from geometry_v11.quality import upright_search as search,solid_evidence
from handling_trial import trial_path,resolve
import development_bench as dev
import experimental_cases as exp

TITLE="angular_contact"
METHODS=("angular",)


def files():
    quality=Path(search.__file__).parent
    return [Path(__file__),Path(native.__file__),native.SOURCE,native.SO,
            *Path(native.__file__).parent.glob("*.py"),
            *(quality/(f+".py") for f in ("upright_search","horizon_fit","edge_steps",
                                           "visibility","solid_evidence","occlusion"))]


def solve(frames,cam,prior=None):
    try:
        box,_,_,_=search.search(frames,cam)
    except measure.NUMERIC as exc:
        box=dict(reason=str(exc)[:72])
    return dict(angular=box)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--rtl",nargs=2)
    args=parser.parse_args()
    require(native.connect(),"native")
    if args.rtl:
        folder=resolve(trial_path(args.rtl[0]),args.rtl[1])
        exp.score(folder,files(),*exp.run(folder,TITLE,METHODS,solve,files()),METHODS)
    else:
        path=dev.predict(TITLE,METHODS,solve,files())
        dev.score(TITLE,METHODS,path,files())
