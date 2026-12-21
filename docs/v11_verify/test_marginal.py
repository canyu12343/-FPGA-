"""Use the same approved training experiments, with both uncertainty models."""
from test_span_check import run,sha,Path,WORK,stamp,store,SINGLE,DRIFT
from geometry_v11 import contour_covariance
import test_span_check

if __name__=="__main__":
    path=WORK/("observability_"+stamp()+".json")
    a,b=[run(v,contour_covariance.consistency) for v in (SINGLE,DRIFT)]
    print(path.name,store(path,dict(train=True,nominal=a,changed=b,script=sha(Path(__file__)),
          protocol=sha(Path(test_span_check.__file__)),check=sha(Path(contour_covariance.__file__))),True))
