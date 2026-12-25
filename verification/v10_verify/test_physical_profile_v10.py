"""Analytical pinhole fixture only. No user images, calibration output or socket."""
import copy,tempfile
import physical_profile_v10 as plan
from test_ipad_fit_v10 import scene,solve,checks
from physical_profile_v10 import Path,np,need,cp,cv2,fixed,pad,signature,json,ROOT
def throws(fn,*args):
    try:fn(*args)
    except (ValueError,KeyError,TypeError):return
    raise AssertionError("invalid record accepted")
def example():
    views,_=scene()
    active=[p for p in views if p[0]%5]
    holds=views[4::5]
    fit=solve(active,18.3)
    spec=dict(camera=fixed(Path(cp.__file__)),opencv=cv2.__version__)
    fit.update(session="unit_test",heldout=6,source_mode="pg200_osc9_raw_corners",width_10_mm=183.,
             height_7_mm=None,receipts={},runner=fixed(Path(pad.__file__)),dependencies=spec,saved_photos=0)
    tag=signature(json.dumps(fit).encode())
    stats=checks(fit,holds)
    report=dict(accepted=True,fit_sha256=tag,**stats)
    v=dict(fit,valid=True,fit_sha256=tag,p95_vertical_px=stats["rect_y_px"]["p95"],checks=stats)
    return active,holds,fit,tag,report,v
def fixture(v):
    return plan.pack(v,Path("SYNTHETIC_ONLY"),signature(json.dumps(v).encode()),{"kind":"test"})
def test():
    active,holds,fit,tag,report,v=example()
    args=["unit_test",active,holds,{},fit,tag,report,v]
    plan.inspect_seal(*args)
    for j,k,value in [(4,"train",42),(4,"fit_ids",[1]+fit["fit_ids"][:-1]),(4,"width_10_mm",180.),
                      (4,"runner","0"*64),(4,"height_7_mm",140.),(6,"n",0),(6,"accepted",False),
                      (7,"rms",.0),(7,"valid",False)]:
        bad=copy.deepcopy(args);bad[j][k]=value
        throws(plan.inspect_seal,*bad)
    for j,value in [(1,active[:-1]),(2,holds[1:]),(3,{"changed":"sha"}),(5,"1"*64)]:
        bad=list(args);bad[j]=value
        throws(plan.inspect_seal,*bad)
    grid,p=fixture(v)
    rows,info=plan.validate(grid,p)
    assert len(rows)==480 and min(np.diff(rows))>=0 and max(rows)==479
    assert info["earlier_rows"]>0 and info["original_last_wait_rows"]>info["last_wait_rows"]
    print("ANALYTIC",p["params"],info)
    for k in ("swap","wire_id","internal_id","epoch","profile_sha256","source_sha256","measurement_verified"):
        throws(plan.validate,grid,dict(p,**{k:1}))
    throws(plan.validate,grid,dict(p,swap=True))
    for k in ("FB_MM_Q4","FRAC","LOOKAHEAD_Y","LOOKBACK_Y","BUF_ROWS","IMG_H","CX_INT"):
        bad=copy.deepcopy(p);bad['params'][k]+=1;throws(plan.validate,grid,bad)
    for k in (0,1,512,2123,len(grid)-1):
        b=bytearray(grid);b[k]^=1;throws(plan.validate,bytes(b),p)
    with tempfile.TemporaryDirectory(dir=ROOT/".sim_out/v10") as tmp:
        path=Path(tmp).resolve()
        files=plan.render(path,grid,p)
        assert len(files)==4
        stream=bytes.fromhex(files["grid_boot.hex"].decode())
        assert plan.unpack(stream)==grid
        for k in (0,1,3,4,6,8,1024,1032,1034,5300,len(stream)-1):
            a=bytearray(stream);a[k]^=1
            throws(plan.unpack,bytes(a))
        assert files["required_rows.hex"].decode().splitlines()==['%03x'%i for i in rows]
        s=files["depth_profile.vh"]
        assert b"V9_CFG_EPOCH=16'd90" in s and b"V9_SCAN_PATH=" in s
        assert s.count(("32'h%08x"%p["wire_id"]).encode())==2
        assert s==plan.render(path,grid,p)["depth_profile.vh"]
        throws(plan.verify,path)
    print("PASS training split, scaled code, 2-eye grid, rows, CRC16, bad IDs and source integrity")
if __name__=="__main__":test()
