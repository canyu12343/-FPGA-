"""Score metric and optical fits of each visible wall, separately from the product."""
import argparse
from pathlib import Path
from dev_pixels import np,require
from geometry_v11 import measure,panels
from geometry_v11.optics import native
from geometry_v11.optics.projective import Pose
from geometry_v11.quality import solid_evidence,visibility
from handling_trial import trial_path,resolve
import development_bench as dev
import experimental_cases as exp
import warp_trial as base
import wall_meter as wall

TITLE="single_wall"
METHODS=("review","height","ratio","face","pair")


def files():
    return [Path(__file__),Path(wall.__file__),Path(wall.seam_height.__file__),*base.files()]


def rebuild(raw,cam,model,ev,faces,method):
    panels.need(faces,"no_panel")
    p=Pose.read(model["corners"],cam)
    f=faces[0].diagnostics
    h=f["height_mm"]
    center=faces[0].corners.mean(0)
    sides=p.side.copy()
    if method=="ratio":
        ratios,errors=np.array(f["aspect_optical"]).T
        panels.need(np.max(errors)<.12 and np.ptp(np.log(ratios))<.06,"perspective_disagrees")
        h=float(np.median(ratios))*p.side[faces[0].axis]
        sides[0]=h
        q=p.center+p.axes[0]*((p.side[0]-h)/2.)
    elif method=="height":
        sides[0]=h
        q=p.center+p.axes[0]*((center-p.center)@p.axes[0])
    else:
        group=faces[:2 if method=="pair" else 1]
        heights=[a.diagnostics["height_mm"] for a in group]
        panels.need(np.ptp(np.log(heights))<.08,"inconsistent_common_edge")
        q=p.center.copy()
        sides[0]=np.mean(heights)
        q+=p.axes[0]*np.mean([(a.corners.mean(0)-q)@p.axes[0] for a in group])
        for a in group:
            k=a.axis
            sides[k]=a.diagnostics["width_mm"]
            q+=p.axes[k]*((a.corners.mean(0)-q)@p.axes[k])
    vertices=Pose(q,p.axes,sides,cam).points()
    shift=wall.lines.projection(vertices,cam)-wall.lines.projection(p.points(),cam)
    panels.need(np.max(np.linalg.norm(shift,axis=2))<8.5 and
                np.max(abs(sides/p.side-1.))<.16,"inconsistent_hull")
    m=dict(measure.geometry(sides[[1,2,0]],vertices,cam),method=model["method"])
    visibility.check(raw,cam,m)
    solid_evidence.check(m,cam,ev.eyes,ev.observed)
    return m


def solve(frames,cam,prior=None):
    try:
        _,ref,ev,_=base.initialize(frames,cam,prior)
    except measure.NUMERIC as e:
        return dict.fromkeys(METHODS,dict(reason=str(e)[:75]))
    good,check=wall.faces(ref,cam,ev.eyes,ev.observed)
    result=dict(review=dict(ref,diagnostic=check))
    for name in METHODS[1:]:
        try:
            m=rebuild(frames,cam,ref,ev,good,name)
            result[name]=dict(m,diagnostic=dict(applied=True,walls=len(good)))
        except measure.NUMERIC as exc:
            result[name]=dict(ref,diagnostic=dict(applied=False,reason=str(exc)[:70]))
    return result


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
