"""Independent inverse-depth slope and height checks; labels only after sealing."""
import argparse
from pathlib import Path
from types import SimpleNamespace
from development_bench import cv2,np,require,predict,score
from geometry_v11.quality import face_planes as tilt,static_review,slabs
from geometry_v11.optics import native
import static_review_score
from geometry_v11 import measure

PREFIX="slope"
METHODS=("review","depth","yaw","level","free")


def sources():
    return [Path(__file__),Path(tilt.__file__),*static_review_score.files()]


def trial(system,b,**kw):
    try:return tilt.solve(system,**kw)
    except measure.NUMERIC as e:return dict(b,unchanged=str(e)[:68])


def compare(frames,cam,prior):
    a=prior["unassisted"]
    floor=prior["floor"]
    try:b=static_review.solve(frames,cam,floor,a)
    except measure.NUMERIC as e:b=dict(reason=str(e)[:68])
    if "dims" not in b:return dict.fromkeys(METHODS,b)
    evidence=native.Evidence(frames)
    chart=native.Chart((floor["normal"],floor["height_mm"]),cam)
    try:
        system=slabs.preparation(chart,evidence.eyes,*evidence.observed,a,photometry=False)
    except measure.NUMERIC as e:
        return dict(review=b,**dict.fromkeys(METHODS[1:],dict(b,unchanged=str(e)[:64])))
    model=tilt.pg.Pose.read(b["corners"],cam)
    return dict(review=dict(b,control=tilt.face_heights(model,system)),depth=trial(system,b),
                yaw=trial(system,b,yaw=True),level=trial(system,b,up=True),free=trial(system,b,free=True))


def analytic():
    rng=np.random.default_rng(52740)
    errors=[]
    for angle in np.arange(.35,1.25,.05):
        rot=cv2.Rodrigues(np.array([.0,angle,0.]))[0]@cv2.Rodrigues(np.array([.26,0.,.03]))[0]
        basis=np.stack((rot[:,1],rot[:,0],rot[:,2]))
        probes=[]
        for k,n in enumerate(basis):
            # Keep the physical patch on the visible side of the horizon.
            # Otherwise the analytic fixture itself has negative disparity.
            rays=np.column_stack([rng.uniform(-.10,.10,(600,2)),np.ones(600)])
            rays=rays[(rays@n)/n[2]>.65][:180]
            require(len(rays)==180,"insufficient visible rays")
            code=(rays@n)*20./n[2]
            code=np.rint(code*64.)/64.
            code[::13]+=rng.uniform(-.45,.45,len(code[::13]))
            patch=tilt.Patch(k,rays,code,.035,7.)
            d,j,w,u=patch.linearize(n)
            require(np.max(abs((rays@n*w)@j))<1.e-7,"failed nuisance elimination")
            probes.append(patch)
        initial=basis@cv2.Rodrigues(rng.uniform(-.013,.013,3))[0]
        out,_=tilt.tilt(probes,SimpleNamespace(axes=initial),free=True)
        errors.append(np.linalg.norm(out-basis))
        fixed,_=tilt.tilt(probes,SimpleNamespace(axes=initial),yaw=True)
        require(np.allclose(fixed[0],initial[0]),"gravity changed")
    try:probes[0].linearize(np.array([1.,0.,0.]))
    except measure.NUMERIC:pass
    else:raise AssertionError("accepted edge-on patch")
    print("tilt",len(errors),max(errors),flush=True)
    require(max(errors)<.0025,"slope estimation")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--self-test",action="store_true")
    parser.add_argument("--score")
    op=parser.parse_args()
    analytic()
    if not op.self_test:
        name=op.score or predict(PREFIX,METHODS,compare,sources())
        score(PREFIX,METHODS,name,sources())
