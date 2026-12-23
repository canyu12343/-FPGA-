"""Do not release geometric step candidates through the product."""
import argparse
from pathlib import Path
from dev_pixels import require
from geometry_v11 import measure
from geometry_v11.optics import native
from handling_trial import trial_path,resolve
import development_bench as dev
import experimental_cases as exp
import branch_geometry as br

TITLE="branches"
METHODS=("steps",)


def files():
    return [Path(__file__),Path(br.__file__),Path(br.detector.__file__),Path(br.target_zone.__file__),
            Path(br.edge_steps.__file__),Path(br.upright_search.__file__),Path(br.hf.__file__)]


def solve(frames,cam,prior=None):
    report={}
    try:
        result=br.fit(frames,cam,report)
    except measure.NUMERIC as e:
        result=dict(reason=str(e)[:75])
    return dict(steps=dict(result,diagnostic=report))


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
