"""Test the two review paths and exercise the receipt guard on altered records."""
from types import SimpleNamespace
from unittest.mock import patch
import contextlib,copy
import dev_pixels as dp
from geometry_v11 import dashboard,same_exposure as review,field_window
from geometry_v11.panels import Rejected

def execute():
    m=review.m
    f=dict(frame_id=45,certificate=dict(tick=1254,loc_ok=True,loc_error=False),
           cfg_epoch=96,calib_id=7,generation=1,crc32=9,seconds=42.)
    ident=m.identity(f)
    box=dict(dims=[100,50,25],xyz=[4,12,620],volume_cm3=125.,rig_range_mm=620.13,
             accuracy_verified=False)
    first=dict(box=None,frame=ident,accuracy_verified=False,reason="single_surface",
               primary_reason="no_supported_fit",method="live_model",ms=5.,surface=dict(found=True))
    proof=dict(cells=5,trusted=200,agree=180,median_px=.071)
    backup=dict(surface=dict(found=True),box=box,reason=None,pixels=2400,depth_proof=proof)
    geom=SimpleNamespace(identity=lambda x:None)
    pipe=SimpleNamespace(geom=geom,compiled=True)
    def call():
        return dashboard.Pipeline.review(pipe,3,f,"rigid")
    def must_fail():
        try:call()
        except Rejected:return
        raise AssertionError("unbound solve")
    with contextlib.ExitStack() as stack:
        mock=lambda owner,key,**kw:stack.enter_context(patch.object(owner,key,**kw))
        main=mock(m,"solve",return_value=first)
        mock(m,"planes",return_value=(None,)*4)
        dark=mock(m,"describe",return_value=dict(dim=False))
        mock(m,"camera",return_value=dict())
        part=mock(review.support_views,"trial",return_value=backup)
        stack.enter_context(patch.object(review.table_native,"LIB",object()))
        for item in (dict(reason="no_position"),dict(reason="unverified_seed"),
                     dict(reason="dim"),dict(reason="no_supported_fit",error="Rejected"),
                     dict(reason=None,box=box)):
            main.return_value=dict(first,primary_reason=item["reason"],**item)
            assert call().get("box")==item.get("box")
        main.return_value=first
        pipe.compiled=False
        assert call()["box"] is None
        pipe.compiled=True
        assert not part.called
        promoted=call()
        assert promoted["support"]["selected"]=="quality" and promoted["box"]==box
        assert not promoted["accuracy_verified"] and promoted["method"]=="rigid"
        assert promoted["frame"]==ident and main.call_count==7 and part.call_count==1
        for k in ident:
            main.return_value=dict(first,frame={**ident,k:"changed"})
            must_fail()
        main.return_value=first
        dark.return_value=dict(dim=True)
        must_fail()
        dark.return_value=dict(dim=False)
        f["certificate"]["loc_error"]=True
        must_fail()
        f["certificate"]["loc_error"]=False
        assert part.call_count==1
        for p in (None,dict(proof,cells=0),dict(proof,agree=201),dict(proof,median_px=float("nan"))):
            part.return_value=dict(backup,depth_proof=p)
            b=call()
            assert not b["box"] and b["support"]["selected"]=="native"
        def stale(*a,**kw):
            f["generation"]+=1
            return backup
        part.side_effect=stale
        must_fail()
        f["generation"]-=1
    # On-disk window contains summaries only. Never include invalid box dimensions.
    win=field_window.Window(dp.WORK)
    win.busy=True
    win.kind="rigid"
    win.ongoing={}
    win.results=[]
    item=dict(promoted,host_ms=15.)
    for ok,value in ((True,item),(False,item),(True,dict(item,depth_proof=None)),
                     (True,dict(item,support=dict(item["support"],original="dim"))),
                     (True,dict(item,frame=dict(ident,cal=3))),(True,dict(item,inherited_dimensions=True))):
        win.ongoing[("rigid",None)]=dict(kind="rigid",frame=copy.deepcopy(ident),arrival=42.,gen=3)
        win.solved("rigid",ok,value)
    a,b,*rest=win.results
    assert a["verified_cells"]==5 and a["box"]["dims"]==box["dims"] and a["support"]["kept"]==2400
    assert "box" in b and b["box"] is None and b["reason"]=="stale"
    assert all(k.get("fault") and not k.get("box") for k in rest)
    print("PASS support availability, identity, darkness, proof, native failure, stale and receipt checks")


if __name__=="__main__":execute()
