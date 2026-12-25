"""Controlled development trial with identical Q6 witnesses under three image models."""
import argparse
from pathlib import Path
from development_bench import predict,score
from geometry_v11 import measure
from geometry_v11.joint import bundle,lines
from geometry_v11.optics import native,edgels
from geometry_v11.quality import slabs,silhouette,photo_bundle as photo

METHODS=("initial","six","light","level","light_level","footprint","short","recess")
PREFIX="slabs"

def files():
    return [Path(__file__),Path(photo.__file__),Path(slabs.__file__),Path(silhouette.__file__),Path(bundle.__file__),Path(lines.__file__),
            native.SO,native.SOURCE,*Path(native.__file__).parent.glob("*.py")]


def test(func):
    try:return func()
    except measure.NUMERIC as e:return dict(reason=str(e)[:64])


def compare(frames,cam,prior):
    original=prior["unassisted"]
    if "dims" not in original:return dict.fromkeys(METHODS,original)
    ev=native.Evidence(frames)
    plane=prior["floor"]
    chart=native.Chart((plane["normal"],plane["height_mm"]),cam)
    try:
        sys=slabs.preparation(chart,ev.eyes,*ev.observed,original)
    except measure.NUMERIC as exc:
        return dict(dict.fromkeys(METHODS,dict(reason=str(exc)[:52])),initial=original)
    short=1+int(sys.seed.side[1]>sys.seed.side[2])
    # The recess is the less observable far plane, fixed by the stronger
    # orthogonal planes and corners. Its coordinate is never a known label.
    recess=short+(0 if sys.seed.axes[short,2]<0. else 3)
    return dict(initial=original,six=test(sys.solve),light=test(lambda:sys.solve(photo=.65)),
                level=test(lambda:sys.solve(gravity=True)),
                light_level=test(lambda:sys.solve(gravity=True,photo=.65)),
                footprint=test(lambda:sys.solve(subset=[1,2,4,5])),
                short=test(lambda:sys.solve(subset=[short,short+3])),
                recess=test(lambda:sys.solve(subset=[recess])))


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--score")
    a=ap.parse_args()
    out=a.score or predict(PREFIX,METHODS,compare,files())
    score(PREFIX,METHODS,out,files())
