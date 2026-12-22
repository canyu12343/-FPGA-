"""One branch for available measured faces, then controlled contact alternatives."""
import argparse
from pathlib import Path
from types import SimpleNamespace
from development_bench import cv2,np,require,predict,score
from geometry_v11.quality import face_planes,contact,static_review,slabs,visibility
from geometry_v11.optics import native
from geometry_v11 import measure
import static_review_score

PREFIX="contact"
METHODS=("review","walls","support","lid","balance")


def sources():
    return [Path(__file__),Path(contact.__file__),Path(face_planes.__file__),*static_review_score.files()]


def compare(frames,cam,prior):
    a=prior["unassisted"]
    floor=prior["floor"]
    try:b=static_review.solve(frames,cam,floor,a)
    except measure.NUMERIC as e:b=dict(reason=str(e)[:68])
    if "dims" not in b:return dict.fromkeys(METHODS,b)
    ev=native.Evidence(frames)
    chart=native.Chart((floor["normal"],floor["height_mm"]),cam)
    result=dict.fromkeys(METHODS,b)
    def checked(item):
        visibility.check(frames,cam,item)
        return item
    try:
        sys=slabs.preparation(chart,ev.eyes,*ev.observed,a,photometry=False)
        if sys.method=="facets":
            out=checked(contact.wall_pair(sys))
            result.update(dict.fromkeys(METHODS[1:],out))
        elif sys.method=="top":
            pose=contact.pg.Pose.read(b["corners"],cam)
            x=contact.inspect(sys,pose,*ev.observed)
            for name in METHODS[2:]:
                try:result[name]=checked(contact.refit(sys,b,x,name))
                except measure.NUMERIC as e:result[name]=dict(b,unchanged=str(e)[:72])
    except measure.NUMERIC as e:
        result.update(dict.fromkeys(METHODS[1:],dict(b,unchanged=str(e)[:72])))
    return result


def analytic():
    cam=dict(fx=605.,fy=605.,cx=310.,cy=245.,baseline_mm=31.,d_cx=0.)
    n=np.array([0.,-1.,0.])
    chart=SimpleNamespace(n=n,u=np.array([1.,0.,0.]),t=np.array([0.,0.,1.]))
    rng=np.random.default_rng(27488)
    pose=contact.pg.Pose(np.array([0.,250.,740.]),np.eye(3)[[1,0,2]]*np.array([[-1.],[1.],[1.]]),
                         np.array([100.,200.,120.]),cam)
    pix=np.mgrid[20:610:5,20:470:5].reshape(2,-1).T
    for gap in (-4.,0.,5.):
        h=300.+gap
        x,z=(pix-[315.,245.]).T
        y=h+.003*x+.002*z+rng.normal(0.,.3,len(pix))
        y[::11]+=8.
        origin,up,num,sectors,scatter=contact.ground(chart,pose,pix,np.c_[x,y,z+740.])
        require(abs(origin[1]-h)<.15 and up@n>.999 and num>150,"contact error")
    try:contact.ground(chart,pose,pix,np.zeros((len(pix),3)))
    except measure.NUMERIC:pass
    else:raise AssertionError("accepted sparse ground")
    print("PASS sub-millimetre local floor on analytic controls",flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--self-test",action="store_true")
    parser.add_argument("--score")
    op=parser.parse_args()
    analytic()
    if not op.self_test:
        name=op.score or predict(PREFIX,METHODS,compare,sources())
        score(PREFIX,METHODS,name,sources())
