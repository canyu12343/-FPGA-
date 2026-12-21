"""E90/E91 negative controls. Does not request a camera or run a fit."""
from test_metric_scene_v10 import config,synthetic,geom,np,throws
from strip_overlay_v10 import rebind,overlay,identity
from optic_stage_v10 import previous
from copy import deepcopy

def check():
    p=config()
    original=deepcopy(p)
    prop=rebind(p)
    assert p==original and prop['epoch']==91 and prop["locator_sources"]==identity()
    base=geom.FrameGeometry(p)
    engine=geom.FrameGeometry(prop)
    assert not base.strip and engine.strip
    assert engine.wire.calib_id!=base.wire.calib_id
    throws(rebind,prop)
    for k,v in (("epoch",90),("locator","other"),("locator_sources",{}),("locator_sha256","0"*64)):
        throws(geom.FrameGeometry,dict(prop,**{k:v}))
    files,_=previous()
    t=files["stereo_vision_top.v"]
    modified=overlay(t)
    throws(overlay,modified)
    for mark in (b"    frontier_locator_v10 #(",b".out_frame_error(loc_frame_error), .out_result_valid(loc_result_valid)"):
        throws(overlay,t.replace(mark,b""))
        throws(overlay,t+mark)
    q=np.full((480,640),900,np.uint16)
    c=np.full(q.shape,130,np.uint8)
    eyes=np.zeros((2,480,640),np.uint8)
    frame=lambda b:synthetic(engine,q,c,eyes,b,geom.sectors(q,c,engine.p))
    blank=frame(None)
    assert engine.check(blank)["proposal"] is None
    assert geom.proposal(q,engine.p) is not None
    # Replaying either the frame header or the old ID must not enable a new locator.
    throws(base.check,blank)
    throws(engine.check,dict(blank,cfg_epoch=90))
    throws(engine.check,dict(blank,calib_id=base.wire.calib_id))
    q[134:246,220:360]=1500
    truth=np.zeros_like(q)
    truth[134:246,220:360]=1500
    expected=geom.proposal(truth,engine.p)
    assert engine.check(frame(expected))["proposal"]==expected
    throws(engine.check,frame(geom.proposal(q,engine.p)))
    c[:,96:160]=146
    assert engine.check(frame(None))["proposal"] is None
    # Losing a strip may disable localisation but never erases safety votes.
    assert engine.check(frame(None))["sectors"][2]==1
    q[134:246,220:360]=3100
    assert engine.check(frame(None))["global_alert"]==2
    print("PASS separate locator receipts, old proposal rejected, missing support cannot suppress alarm")
if __name__=="__main__":check()
