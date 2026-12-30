"""Check both reconstructions of all scene definitions and signed hand turns."""
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from begin import start,room
if __name__=="__main__":
    start()
from minimal import geometry
from route import cases,step,np


def check():
    peak=0.
    n=0
    for (cam,a),(replica,b) in zip(cases(),geometry.cases(),strict=True):
        room()
        assert cam==replica
        for turn in (0.,-60.,-31.5,20.,51.,65.):
            v,w=step(a,cam,turn),geometry.step(b,cam,turn)
            error=np.max(abs(v-w))
            assert np.isfinite(error) and error<1.e-8
            peak=max(peak,error)
            n+=1
    assert n==168*6
    print('agree',n,'max mm',float(peak),room())


if __name__=="__main__":
    check()
