"""Image direction constraints isolated from the score table and nominal dimensions."""
import argparse
from pathlib import Path
from types import SimpleNamespace
from development_bench import cv2,np,require,predict,score
from geometry_v11.quality import edge_axes as axes, static_review,slabs
from geometry_v11.optics import native
import static_review_score
from geometry_v11 import measure

PREFIX="pencils"
METHODS=("review","full","upright","anchored","leave_edge")


def sources():
    return [Path(__file__),Path(axes.__file__),*static_review_score.files()]


def trial(solver,obs,fallback,**kw):
    try:
        if kw.pop("jack",False):return axes.jackknife(solver,obs)
        return axes.solve(solver,obs,**kw)
    except measure.NUMERIC as exc:
        return dict(fallback,unchanged=str(exc)[:64])


def compare(frames,cam,prior):
    a=prior["unassisted"]
    floor=prior["floor"]
    try:b=static_review.solve(frames,cam,floor,a)
    except measure.NUMERIC as e:b=dict(reason=str(e)[:68])
    if "dims" not in b:return dict.fromkeys(METHODS,b)
    evidence=native.Evidence(frames)
    chart=native.Chart((floor["normal"],floor["height_mm"]),cam)
    try:
        scene=slabs.preparation(chart,evidence.eyes,*evidence.observed,a,photometry=False)
        obs=axes.observe(scene)
    except measure.NUMERIC as e:
        return dict(review=b,**dict.fromkeys(METHODS[1:],dict(b,unchanged=str(e)[:64])))
    return dict(review=b,full=trial(scene,obs,b),upright=trial(scene,obs,b,lock_up=True),
                anchored=trial(scene,obs,b,level=True),leave_edge=trial(scene,obs,b,jack=True))


def analytic():
    cam=dict(fx=610.,fy=599.,cx=322.,cy=218.,baseline_mm=31.,d_cx=.12)
    orig=np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
    rng=np.random.default_rng(77121)
    def test(az,noise):
        rot=cv2.Rodrigues(np.array([.24,az,-.03]))[0]
        real=axes.pg.Pose(np.array([48.,19.,910.]),orig@rot.T,np.array([240.,309.,161.]),cam)
        initial=real.axes@cv2.Rodrigues(np.array([.013,-.022,.008]))[0].T
        seed=axes.pg.Pose(real.center,initial,real.side,cam)
        edges=np.repeat(axes.lines.TRANSITIONS,48,axis=0)
        a,b=edges.T
        t=np.tile(np.linspace(.08,.92,48),12)[:,None]
        p=real.points()
        uv=axes.lines.projection(p[a]*(1.-t)+p[b]*t,cam)
        uv+=rng.normal(0.,noise,uv.shape)
        uv[:,2::13]+=rng.normal(0.,noise*10,uv[:,2::13].shape)
        lines=SimpleNamespace(edges=edges,target=uv,spread=np.ones(len(a)))
        sys=SimpleNamespace(groups=[lines],chart=SimpleNamespace(cam=cam))
        obs=axes.observe(sys)
        result,s=axes.orient(obs,seed)
        error=np.linalg.norm(real.axes-result)
        require(s["residual"]<s["initial"] and error<.006,"cannot recover orientation")
        same,_=axes.orient(obs,seed,upright=True)
        require(np.allclose(same[0],initial[0]),"up-axis constraint")
        return error
    values=[test(angle,n) for angle in np.arange(-.9,1.,.1) for n in [0.,.13]]
    print("PASS",len(values),"orientations",max(values),flush=True)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--self-test",action="store_true")
    parser.add_argument("--score")
    op=parser.parse_args()
    analytic()
    if not op.self_test:
        name=op.score or predict(PREFIX,METHODS,compare,sources())
        score(PREFIX,METHODS,name,sources())
