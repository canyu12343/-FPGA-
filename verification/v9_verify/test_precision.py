"""Dimensions, volume and optical sensitivity are simultaneous constraints."""
from test_contest_station import BOX
from contest_precision_v9 import screen,check_scale,budget,FACTOR
from statistics import NormalDist
from copy import deepcopy
import math


def test():
    assert abs((1.-NormalDist().cdf(FACTOR))*8-.05)<1.e-12
    for z,b in [(500,1.),(749.999,1.),(750,1.5),(1000,1.5),(1500,2.),(2000,2.),(2500,3.),(3000,3.)]:
        assert budget(z)==b
        for index,c in enumerate("LWHV"):
            v=[.04]*4
            v[index]=.999*b/FACTOR
            r=check_scale(z,v)
            assert r["highest"]==c and r["within"]
            v[index]*=1.002
            r=check_scale(z,v)
            assert not r["within"] and r["conditional"]
    shape=(480,640)
    m=deepcopy(BOX)
    assert screen(m,shape)["reason"]=="missing_precision"
    s=m["fit"]["statistics"]=dict(sigma_pct=[.2,.1,.12,.4])
    d=m["fit"]["observed_depth"]=dict(depth_mm=1500.)
    assert screen(m,shape)["precision"]["within"]
    s["sigma_pct"][-1]=1.
    assert screen(m,shape)["reason"]=="joint_sensitivity"
    s["sigma_pct"][-1]=.2
    assert screen(m,(120,160))["reason"]=="thumbnail_diagnostic_only"
    for v in ([],[0.1]*3,[.1]*5,[None]*4,[-.1]*4,[0.]*4,[math.nan]*4,[math.inf]*4):
        s["sigma_pct"]=v
        assert screen(m,shape)["reason"]=="missing_precision"
    s["sigma_pct"]=[.1]*4
    for z in (None,float("nan"),float("inf"),-1,0):
        d["depth_mm"]=z
        assert screen(m,shape)["reason"]=="missing_precision"
    d["depth_mm"]=2000.
    for other in (dict(m,publishable=False),dict(m,valid=False),
                  dict(m,fit=dict(m["fit"],accepted=False)),dict(m,plane_n=[0.,-.6,-.8],fit=dict(m["fit"],change_fraction=.1))):
        assert "reason" in screen(other,shape)
    print("PASS all distance bands, L/W/H/V including volume-only, invalid statistics, original vetoes")


if __name__=="__main__":test()
