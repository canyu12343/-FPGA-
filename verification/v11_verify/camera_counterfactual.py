"""Perturbation of inferred corners only. No recalculation of image matches.

A hidden vertex is inferred. Its nominal projection is an extrapolation, not
a new optical observation. These records are never eligible as live readings.
"""
import argparse
from functools import lru_cache
from pathlib import Path
import calibration_envelope as envelope
from development_bench import predict,score,require,np
from geometry_v11.quality import optical_range as lens
from geometry_v11 import measure
from geometry_v11.joint import lines

METHODS=("baseline","square","extra_radial","radial_only")
PREFIX="pitch_development"


def files():
    return [Path(__file__),Path(envelope.__file__),Path(lens.__file__),envelope.PATH/"fit.json"]


@lru_cache(maxsize=1)
def optics():
    fit,poses,board=envelope.load()
    installed=lens.Pair.load(fit)
    alternatives={k:lens.Pair.fit(poses,board,**envelope.VARIANTS[k]) for k in METHODS[1:]}
    return fit,installed,alternatives


def rigid(ideal,cam):
    """Nearest orthogonal basis from the eight matching, consistently ordered vertices."""
    a=lines.COEFFICIENTS-.5
    m=a.T@ideal*.5
    u,_,v=np.linalg.svd(m)
    basis=u@v
    side=np.einsum("ij,ij->i",m,basis)
    xyz=ideal.mean(0)+(a*side)@basis
    return measure.geometry(side[[1,2,0]],xyz,cam)


def change(a,cam):
    fit,installed,others=optics()
    rot=np.asarray(fit["R1"])
    require(abs(cam["fx"]-fit["fx"])<1.e-6 and
            abs(cam["baseline_mm"]-fit["baseline_mm"])<1.e-6,"incompatible calibration")
    pts=np.asarray(a["corners"])
    raw=installed.project(pts@rot)
    require(np.allclose(installed.reconstruct(raw)@rot.T,pts,rtol=1.e-6,atol=.001),"model inverse")
    result={}
    for k,model in others.items():
        try:
            perturbed=model.reconstruct(raw)@rot.T
            out=rigid(perturbed,cam)
            dist=np.linalg.norm(perturbed-out["corners"],axis=1)
            out.update(perturbation_only=True,distortion_mm=float(dist.max()))
        except measure.NUMERIC as exc:
            out=dict(reason=str(exc))
        result[k]=out
    return result


def run(frames,cam,prior):
    a=prior["unassisted"]
    if "dims" not in a:
        return dict.fromkeys(METHODS,a)
    return dict(baseline=a,**change(a,cam))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--score")
    args=parser.parse_args()
    if args.score:
        score(PREFIX,METHODS,args.score,files())
    else:
        predict(PREFIX,METHODS,run,files())
