"""Analytic click sensitivity tests. Known corners never enter a benchmark."""
from dev_pixels import np,cv2,require
from geometry_v11 import measure
from geometry_v11.joint import lines
from geometry_v11.studio import guide_corner as tool
from geometry_v11.studio import guide_rays as rays
import test_pixel_prism as test


def solve(c,ev,marks,report):
    points,ids=rays.clicks(marks)
    vertex,stats=rays.choose(c,ev,points,ids)
    report.update(stats)
    fit=tool.adjust(c,ev,points,ids,vertex)
    return tool.evidence(c,ev,fit,points,ids,report)


def run():
    cv2.setNumThreads(1)
    rng=np.random.default_rng(230391)
    faults=0
    for bad in [[],np.zeros((4,2)),[[10,10],[10,19],[20,18],[3,np.nan]],
                [[50,30],[700,14],[92,70],[50,92]],[[12,86],[17,80],[50,77],[12,90]],
                [[20,50],[120,50],[90,180],[100,50]],np.zeros((3,3))]:
        try:rays.clicks(bad)
        except ValueError:faults+=1
    require(faults==7,"accepted malformed inputs")
    seen=0
    errs=[]
    for j in range(8):
        c,e,v,_=test.fixture(j)
        uv=rays.suggest(v,c.cam)
        expected=lines.basis(v)[1]
        target=np.r_[np.sort(expected[1:])[::-1],expected[0]]
        pts,ids=rays.clicks(uv)
        unit,peak,_,_,err=rays.trials(c,pts,ids)
        require(err.mean(1).min()<1.5,"projection convention")
        detail={}
        try:
            obj=solve(c,e,uv+rng.uniform(-1.,1.,uv.shape),detail)
            seen+=1
            error=100.*(obj["dims"]/target-1.)
            errs.append(max(abs(error)))
            print(j,np.round(error,3),detail["tiles"],np.round(detail["probe"]["advantage"],3))
        except measure.NUMERIC as exc:
            print(j,str(exc)[:65],detail)
    print("resolved",seen,"abs max",max(errs,default=None))
    require(seen>=5 and max(errs)<15.,"seeded geometry")
    print("PASS selected corner",faults)


if __name__=="__main__":
    run()
