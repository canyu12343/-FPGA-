"""No field input. Exercise skipped, late and mixed acquisition windows including rollover."""
from dev_pixels import Path,WORK,json
from geometry_v11.field_window import Window,digest,summarize
from types import SimpleNamespace as Obj
from tempfile import TemporaryDirectory
from score_window import evaluate


def row(i):
    return dict(frame_id=(0xfffffffe+i)&0xffffffff,generation=13,crc32=i+200,
        cfg_epoch=95,calib_id=8645,seconds=200.+i/30.,
        certificate=dict(tick=(-2*900000+900000*i)&0xffffffffffffffff,invalid=1200,excluded=12300,
           found=1,skew_lines=-.25,loc_ok=True,loc_error=False,alert_ms=32.,location_ms=33.,
           max_q=2201,global_alert=1))


def run():
    with TemporaryDirectory(dir=WORK) as td:
        out=Path(td)
        (out/"start.json").write_bytes(b"{}")
        clock=[200.]
        win=Window(out,clock=lambda:clock[0])
        source=Obj(rx=Obj(closed=False),geom=Obj(identity=lambda f:None),follow=Obj(active=lambda:False),
                   latest=lambda:(38,row(0),0,{}))
        assert win.begin(source)["ok"] and win.read()["remaining"]==15.
        assert win.begin(source)==dict(ok=False,why="busy")
        records=[row(i) for i in range(-1,452)]
        from geometry_v11.measure import identity
        def offer(i,kind,present,ok=True):
            f=row(i)
            win.started_solve(kind,38,f)
            b=dict(dims=[150.,100.,80.],volume_cm3=1200.,xyz=[15.,0.,940.],rig_range_mm=940.)
            v=dict(frame=identity(f),method=kind,box=b if present else None,ms=10.,host_ms=16.,
                   reason="test",surface=dict(found=True),raw="must_not_appear")
            win.solved(kind,ok,v)
        offer(-1,"rigid",True)
        offer(2,"rigid",True)
        offer(22,"rigid",True,False)
        offer(100,"rigid",False)
        offer(255,"fast",False)
        # Two outstanding exposures must survive reverse completion order.
        for i in [311,312]:win.started_solve("fast",38,row(i),slot=i)
        for i in [312,311]:
            win.solved("fast",True,dict(frame=identity(row(i)),method="fast",ms=32.,host_ms=39.,
                         reason="verified_area",surface=dict(found=True)),slot=i)
        offer(450,"rigid",True)
        win.started_solve("rigid",38,row(449))
        clock[0]=215.3
        win.collect(records)
        assert win.busy
        offer(449,"rigid",True)
        win.collect([])
        done=win.read()
        assert not win.busy and done["status"]=="done"
        p=out/(done["name"]+".json")
        payload=p.read_bytes()
        assert digest(payload)==done["sha"]==p.with_suffix(".sha256").read_text().strip()
        assert b"must_not_appear" not in payload
        s=json.loads(payload)
        v=done["summary"]
        assert not v["faults"] and v["board_hz"]==30. and v["gaps"]==0
        assert v["full"]==2 and v["n"]==450 and v["solvers"]["rigid"]["attempts"]==4
        assert v["solvers"]["fast"]["attempts"]==3 and v["solvers"]["fast"]["faults"]==0
        assert v["sides"][0]==[150.,100.,80.]
        result=evaluate(s,1000,[150,100,80,940])
        assert result["object_and_center_rate"]==.50 and result["including_volume"]==2
        miss=evaluate(s,1000,[150,100,80,900])
        assert miss["object_and_center_rate"]==0 and miss["including_volume"]==0
        assert summarize(s["frames"][1:200]+s["frames"][201:],s["attempts"])["gaps"]==1
        s["frames"][5]["frame"]["generation"]+=1
        assert "source_reset" in summarize(s["frames"],s["attempts"])["faults"]
        assert not win.read()["summary"]["faults"]
        clock[0]=200.
        assert win.begin(source)["ok"]
        win.collect([],True)
        assert "interrupted" in win.read()["summary"]["faults"]
        # A second, disjoint mode deliberately counts frames after loss and
        # raw gaps separately. One missing proof must never become a pass.
        ref=dict(empty=identity(row(-40)),seed=identity(row(-25)))
        source.follow=Obj(active=lambda:True,trial_anchor=lambda seconds:None)
        assert win.begin(source)["why"]=="following"
        source.follow.trial_anchor=lambda seconds:ref
        assert win.begin(source,"rigid")["why"]=="mode_changed"
        assert win.begin(source,"refit")["kind"]=="refit"
        for ix in (1,4,5):
            f=row(ix)
            win.started_solve("refit",38,f)
            obj=dict(dims=[150.,100.,80.],volume_cm3=1200.,xyz=[15.,0.,940.],rig_range_mm=940.)
            job=dict(frame=identity(f),method="refit",box=obj,ms=12.,host_ms=25.,label="remeasured",
                 source_frame=ref["seed"],empty=ref["empty"],depth_proof={"cells":4 if ix!=4 else 3},
                 inherited_dimensions=ix==5,source_method="bench")
            win.solved("refit",True,job)
        # No cold shape may be counted inside a refit window.
        offer(30,"rigid",True)
        clock[0]=216.
        win.collect(records)
        d=win.read()
        assert d["status"]=="done" and d["summary"]["full"]==1
        v=d["summary"]["solvers"]["refit"]
        assert v["attempts"]==450 and v["not_attempted"]==447 and v["faults"]==2
        proof=json.loads((out/(d["name"]+".json")).read_bytes())
        assert evaluate(proof,1000,[150.,100.,80.,940.])["object_and_center_rate"]==1./450.
    print("PASS whole interval, cold and refit, stale, disjoint labels, lost track, stop, rollover and late results")


if __name__=="__main__":run()
