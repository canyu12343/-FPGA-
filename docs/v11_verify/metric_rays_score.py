"""Controlled replay of physical grid and lens-model perturbations on a sealed roster."""
from pathlib import Path
import argparse
import numpy as np
from development_bench import predict,score,require,cv2,sha
from geometry_v11.quality import metric_rays as rays,optical_range
from geometry_v11.optics import native
import calibration_envelope as opt
import studio_archive as history
import ray_scale_score as base

PREFIX="metric_ray"
METHODS=("review","exact","window","extra_radial","constrained","refit")
MODES=("exact","window","extra_radial","constrained")


def sources():
    return [Path(t.__file__) for t in (opt,optical_range,rays,history)]+[Path(__file__),*base.sources()]


def prepare():
    cv2.setNumThreads(1)
    record,poses,points=opt.load()
    _,cam,maps,identity=history.station()
    require(identity==opt.DIGEST and opt.DIGEST==sha(opt.PATH/"fit.json"),"optical pair binding")
    primary=optical_range.Pair.load(record)
    radial=optical_range.Pair.fit(poses,points,radial3=True)
    tied=optical_range.Pair.fit(poses,points,radial3=True,square=True,symmetric=True)
    models=dict(exact=(primary,0.),window=(primary,2.),extra_radial=(radial,2.),constrained=(tied,2.))
    result={k:rays.fields(m,maps,cam,sigma) for k,(m,sigma) in models.items()}
    for k,f in result.items():print(k,f.summarize(),flush=True)
    return result


def compare(models,frames,cam,prior):
    a=prior["unassisted"]
    b=base.test(lambda:base.review.solve(frames,cam,prior["floor"],a))
    if "dims" not in b:return dict.fromkeys(METHODS,b)
    g=base.rs.Gauge.read(b,cam)
    data=g.sample(*native.Evidence(frames).observed)
    def solve(m,refit=False):
        return base.test(lambda:models[m].correction(g,data,refit=refit))
    return dict(review=b,refit=solve("constrained",True),**{k:solve(k) for k in MODES})


def self_test():
    k=np.array([[600.,0.,320.],[0.,600.,240.],[0.,0.,1.]])
    cam=dict(fx=600.,fy=600.,cx=320.,cy=240.,d_cx=0.,baseline_mm=30.)
    model=optical_range.Pair((k,k),(np.zeros(5),)*2,np.eye(3),np.array([-30.,0.,0.]),0.)
    y,x=np.indices((480,640))
    valid=(x<639)&(y<479)
    maps=[(valid,(x,y,x*0,y*0)),(valid,(x,y,x*0+1,y*0+3))]
    xy=np.array([[360.,240.],[153.,71.],[100.,205.],[483.,307.]])
    q=np.array([5.25,8.5,16.125,34.25])
    for sigma in [0.,2.]:
        field=rays.fields(model,maps,cam,sigma)
        code,shift=field.transfer(xy,q)
        require(np.allclose(code,q-1./16.,atol=1.e-7) and
                np.allclose(shift,[-1./16.,-3./16.],atol=1.e-7),"ray signs or Q4 scaling")
        for bad in [xy-150,xy+240,xy*np.nan]:
            require("reason" in base.test(lambda:field.transfer(bad,q)),"invalid address")
    print("PASS known Q4 displacement in both axes, blurred and unblurred, invalid domain",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--self-test",action="store_true")
    parser.add_argument("--score")
    op=parser.parse_args()
    self_test()
    if not op.self_test:
        if not op.score:
            fields=prepare()
            from functools import partial
            op.score=predict(PREFIX,METHODS,partial(compare,fields),sources())
        score(PREFIX,METHODS,op.score,sources())
