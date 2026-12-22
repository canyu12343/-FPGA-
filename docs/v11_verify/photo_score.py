"""Controlled development trial with identical Q6 witnesses under three image models."""
import argparse
from pathlib import Path
from development_bench import predict,score
from geometry_v11 import measure
from geometry_v11.joint import bundle,lines
from geometry_v11.optics import native,edgels
from geometry_v11.quality import photo_bundle as photo

METHODS=("initial","line","hybrid","full","stiff","apparent","hybrid_mid")
PREFIX="brightness"

def files():
    return [Path(__file__),Path(photo.__file__),Path(bundle.__file__),Path(lines.__file__),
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
    def estimates(mode,options):
        try:
            solver=photo.refit(chart,ev.eyes,*ev.observed,original,mode=mode)
        except measure.NUMERIC as exc:
            return {k:dict(reason=str(exc)[:64]) for k in options}
        return {k:test(lambda:solver(*args)) for k,args in options.items()}
    return dict(initial=original,**estimates(lines.extract,dict(line=(0.,),hybrid=(.65,),
                full=(1.,),stiff=(.65,.0001))),**estimates(edgels.extract,
                dict(apparent=(0.,),hybrid_mid=(.65,))))


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--score")
    a=ap.parse_args()
    out=a.score or predict(PREFIX,METHODS,compare,files())
    score(PREFIX,METHODS,out,files())
