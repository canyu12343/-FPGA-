"""Independent stereo range and pedestal hypotheses, fixed left silhouette."""
from pathlib import Path
import argparse
import numpy as np
from development_bench import predict,score,get,path,sha,require
import static_review_score as parent
from geometry_v11 import measure,support_profile
from geometry_v11.optics import native
from geometry_v11.quality import ray_scale as rs,static_review as review

PREFIX="scale_witness"
METHODS=("review","all","axes","photometric","support","axial_boundary")


def sources():
    return [Path(__file__),Path(rs.__file__),Path(support_profile.__file__),*parent.files()]


def test(func):
    try:return func()
    except measure.NUMERIC as e:return dict(reason=str(e)[:72])


def compare(frames,cam,prior):
    k=prior["floor"]
    a=prior["unassisted"]
    b=test(lambda:review.solve(frames,cam,k,a))
    if "dims" not in b:return dict.fromkeys(METHODS,b)
    ev=native.Evidence(frames)
    q,stable=ev.observed
    shared=stable & rs.repeated_axes(frames)
    g=rs.Gauge.read(b,cam)
    def refit():
        chart=native.Chart((k["normal"],k["height_mm"]),cam)
        s=review.slabs.preparation(chart,ev.eyes,q,shared,a,photometry=False)
        d,metrics=review.evaluate(s)
        review.visibility.check(frames,cam,d)
        return dict(d,checks=metrics)
    return dict(review=b,
                all=test(lambda:g.apply(g.stereo(g.sample(q,stable)))),
                axes=test(lambda:g.apply(g.stereo(g.sample(q,shared)))),
                photometric=test(lambda:g.apply(g.optical(g.sample(q,stable),ev.eyes))),
                support=test(lambda:g.apply(g.ground(k))),axial_boundary=test(refit))


def proof():
    x=np.linspace(6.,49.,143)
    for factor in np.linspace(.95,1.055,36):
        c=np.rint(64*x/factor)/64.
        c[::6]+=2.
        out=rs.robust(x,c,np.ones_like(x))
        require(abs(factor-out["factor"])<.00033,"scale sign or outlier control")
    for bad in (x*0.,x*2.,x*np.nan):
        require("reason" in test(lambda:rs.robust(x,bad,x)),"invalid rays")
    print("PASS scale sign, quantization and contamination",flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("--score")
    p.add_argument("--self-test",action="store_true")
    args=p.parse_args()
    proof()
    if not args.self_test:
        name=args.score or predict(PREFIX,METHODS,compare,sources())
        score(PREFIX,METHODS,name,sources())
