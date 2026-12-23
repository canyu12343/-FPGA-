"""Derivative of mixed surface coverage with nonuniform foreground and background."""
from dev_pixels import np,cv2,require
from geometry_v11.joint import lines
import test_pixel_prism as test
import facet_cells as cells


def test_cells():
    cv2.setNumThreads(1)
    rng=np.random.default_rng(614210)
    errors=[]
    shift=[]
    for j in (0,3,5,7):
        c,e,v,seed=test.fixture(j)
        task=cells.LocalImage(c,e,seed,"free",limit=2400)
        for part,uv in zip(task.eyes,task.pose.proj):
            cols=rng.uniform(10.,230.,(len(part.begin),part.n))
            levels=cols[part.zone]
            _,aux=cells.image.cover(part.pixels,uv,part.faces,1.)
            J=cells.jacobian(part.faces,aux,levels)
            def draw(q):
                f,_=cells.image.cover(part.pixels,q,part.faces,1.,False)
                return np.sum(cells.mix(f)*levels,axis=1)
            dv=rng.standard_normal(uv.shape)
            step=1.e-5
            numeric=(draw(uv+step*dv)-draw(uv-step*dv))/(2.*step)
            errors.append(np.linalg.norm(numeric-J@dv.ravel())/np.linalg.norm(numeric))
            loss,_,H,g=part.normal(uv,1.,np.eye(16))
            require(np.linalg.norm(H-H.T)<1.e-5 and np.linalg.eigvalsh(H).min()>-1.e-6,
                    "invalid reduced normal matrix")
        out,stats=task.solution()
        truth=lines.projection(v,c.cam)
        before=task.pose.proj-truth
        after=lines.projection(np.array(out["corners"]),c.cam)-truth
        shift.append(np.sqrt(np.mean(np.array([before,after])**2,axis=(1,2,3))))
        print(j,np.round(shift[-1],4),stats["footprint"],flush=True)
    a,b=np.array(shift).T
    require(max(errors)<1.e-6 and (b<a).all(),"cell solver")
    print("PASS local illumination",max(errors),"rms",np.median(a),np.median(b))


if __name__=="__main__":
    test_cells()
