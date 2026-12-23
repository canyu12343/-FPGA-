"""Construct both-eye margin and front-bearing counterexamples independently."""
from dev_pixels import require,np
from geometry_v11 import measure
from geometry_v11.joint import lines
from test_seam import CAM,draw,world
import endpoints as ep


def refuse(obj,z,name):
    try:ep.check(obj,z)
    except ValueError as e:
        require(str(e)==name,"unrelated rejection")
    else:raise AssertionError(name+" accepted")


def run():
    for i in range(8):
        w=world(i)
        v=lines.COEFFICIENTS@w["axes"]+w["position"]
        facing=lines.facing(v,CAM)
        corner=int(lines.BITS[1:]@facing[1,1:])
        sides=np.array([corner^2,corner^4])
        if v[sides[0],0]>v[sides[1],0]:sides=sides[::-1]
        order=corner^(np.arange(8)&1)^np.where(np.arange(8)&2,sides[0]^corner,0)^np.where(
            np.arange(8)&4,sides[1]^corner,0)
        hull=v[order]
        shape=measure.geometry(w["dimensions"],hull,CAM)
        to_front=w["axes"][0]/np.linalg.norm(w["axes"][0])
        forward=np.cross(to_front,np.array([1.,0.,0.]))
        depths=hull[[2,0,4]]@forward
        z=CAM["fx"]*CAM["baseline_mm"]/depths
        proof=ep.check(shape,z)
        require(min(proof["room_px"])>=ep.CLEAR and proof["fold_gap"]>0.,"proper prism")
        obs=ep.follow(draw(v),shape,CAM)
        require(len(obs["inner"])==4 and np.isfinite(obs["gain"]).all(),"junction")
        for eye in ("left","right"):
            for axis,top in ((0,639.),(1,479.)):
                for limit in (ep.CLEAR-.01,top-ep.CLEAR+.01):
                    upd=np.asarray(shape[eye]).copy()
                    upd[-1,axis]=limit
                    refuse(dict(shape,**{eye:upd.tolist()}),z,"stereo_exterior_missing")
        refuse(shape,[z[1]+1.,z[1],z[2]],"reversed_hinge")
        refuse(shape,[z[0],z[1],z[1]+1.],"reversed_hinge")
        refuse(shape,[np.nan,z[1],z[2]],"invalid_fold")
    print("PASS eight poses, 64 cropped limits, 16 concave folds, 8 invalid observations")


if __name__=="__main__":run()
