"""Observability controls. No camera or stored image needed."""
from unittest.mock import patch
from dev_pixels import np, require, cv2
from geometry_v11.studio import surface_stage as stage
from geometry_v11.studio import cargo_voter as vote, cargo_points as points
from test_surface_slot import fixture,observation


def proposal(x=301,z=900.,height=386.):
    return dict(available=True,cause="ok",pixel=[x,202],floor=dict(height_mm=height),
                record={"uv":[x,202]},component=dict(window=[x-50,151,x+50,253],middle_z_mm=z))


def witness(unit,i,n=1,r=None,gen=1,extra=0):
    if r is None:r=proposal()
    with patch.object(vote.cargo_edges,"proof",return_value=[dict(side="test")]*n):
        result=unit.witness(r,None,None,i&0xffffffff,i*900000+extra,gen)
        return vote.release(result)


def test_clock():
    now=vote.Support()
    require(not witness(now,1,0)[1:],"unsupported proposal")
    require("confirmed" not in witness(now,2),"too few observations")
    require("confirmed" in witness(now,3),"confirmation")
    require("confirmed" not in witness(now,4,0),"current outline absent")
    require("conservative" in witness(now,5,2),"both boundaries")
    require(not witness(now,6,2,dict(available=False)),"no coasting")
    for change in [dict(gen=2),dict(extra=-400000),dict(extra=400000),dict(r=proposal(344)),
                   dict(r=proposal(z=1177.)),dict(r=proposal(height=440.))]:
        now.reset()
        for k in range(3):witness(now,k,2)
        require("stable" not in witness(now,3,2,**change),"identity change")
    for stamp in [2,6,1]:
        now.reset()
        for k in range(3):witness(now,k,2)
        require("stable" not in witness(now,stamp,2),"clock discontinuity")
    now.reset()
    for k in (0xfffffffe,0xffffffff):witness(now,k,2)
    require("conservative" in witness(now,1<<32,2),"frame counter wrap")
    now.reset()
    for k in (0,1,2):witness(now,k,2)
    require("confirmed" in witness(now,4,2),"single skip")
    for k in (5,6,7,8):witness(now,k,2,dict(available=False))
    require("stable" not in witness(now,9,2),"expired unobserved history")


def test_marker():
    cam,q,c,face,box,*_=fixture(4)
    f,m,o,data=observation(cam,q,c,face)
    m["rx_generation"]=1
    with patch.object(points,"connect",return_value=False):
        unit=stage.Marker()
        first=unit.update(f,m,o,data)
        require(first["source"]=="plane" and first["token"]==m["frame"],"primary")
        require(not unit.update(f,m,{},data)["available"],"optional off")
    with patch.object(points,"connect",return_value=True), \
        patch.object(points,"observe",side_effect=lambda *args:proposal()) as seen, \
        patch.object(vote.cargo_edges,"proof",return_value=[dict(side="left"),dict(side="right")]):
        unit=stage.Marker()
        def get(i,obs=None):
            f["frame_id"]=i
            m["frame"]["id"]=i
            f["certificate"]["tick"]=i*900000
            m["frame"]["tick"]=str(i*900000)
            return unit.update(f,m,obs or {},data)
        for i in (1,2):require(not get(i)["available"],"early release")
        sample=get(3)
        require(sample["source"]=="standing" and sample["token"]["id"]==3,"secondary missing")
        m["dark"]=True
        require(not get(4)["available"] and seen.call_count==3,"bad lighting")
        m["dark"]=False
        require(not get(5)["available"],"bad history")
        require(get(6,o)["source"]=="plane" and seen.call_count==4,"prefer model")
        require(not get(7)["available"],"no old votes")
        unit.reset()
        for i in (8,9):require(not get(i)["available"],"reset")
        require(sample["token"]["id"]==3,"mutable frame alias")
        o["plane"]["corners"]=(face+np.array([0.,0.,900.])).tolist()
        incorrect=get(10,o)
        require(not incorrect["available"] and incorrect["reason"]=="no_supported_slot","model veto")
        require(not get(11)["available"],"no promotion after model veto")
        f["xyz_crc"]^=1
        require(get(12)["reason"]=="changed_cloud","stale wire")
        require(unit.report()["samples"]==12,"missing history")


if __name__=="__main__":
    cv2.setNumThreads(1)
    test_clock()
    test_marker()
    print("PASS time, lineage, clock wrap, field continuity, source priority and current evidence")
