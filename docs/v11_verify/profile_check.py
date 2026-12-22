"""Do explicit optical-step and repeated-frame fits change the dimensional error?"""
import argparse
from pathlib import Path
from development_bench import predict,score
from geometry_v11 import measure
from geometry_v11.joint import current
from geometry_v11.optics import native,adjust,edgels
from geometry_v11.quality import edge_profile as edge


METHODS=("initial","repeated","edge","level","optical","stiff","slope")
PREFIX="psf"


def files():
    return [Path(__file__),Path(edge.__file__),Path(current.__file__),native.SO,native.SOURCE,
            *Path(native.__file__).parent.glob("*.py")]


def test(func):
    try:return func()
    except measure.NUMERIC as e:return dict(reason=str(e)[:64])


def compare(frames,cam,prior):
    original=prior["unassisted"]
    if "dims" not in original:return dict.fromkeys(METHODS,original)
    ev=native.Evidence(frames)
    plane=prior["floor"]
    chart=native.Chart((plane["normal"],plane["height_mm"]),cam)
    def repeated():
        engine=current.Refit(chart,ev.eyes,*ev.observed,original)
        return edge.repeat(engine,frames,cam)
    def fit(mode,level,mix=(1.,1.,1.)):
        value,details=adjust.run(chart,ev.eyes,*ev.observed,original,edges=mode,level=level,mix=mix)
        return dict(value,fit=details,method=original["method"])
    return dict(initial=original,repeated=test(repeated),
                edge=test(lambda:fit(edgels.extract,.007)),
                level=test(lambda:fit(edgels.extract,1.e-5)),
                optical=test(lambda:fit(edge.optical,.007)),
                stiff=test(lambda:fit(edge.optical,1.e-5)),
                slope=test(lambda:fit(edge.optical,.007,(1.,.4,1.))))


if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("--score")
    a=ap.parse_args()
    out=a.score or predict(PREFIX,METHODS,compare,files())
    score(PREFIX,METHODS,out,files())
