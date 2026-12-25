"""Temporary protocol fixtures only. No live device, network or paired field photos."""
from object_wire import inputs,decode,SIM,Path,np,json,protocol
from contest_record_v9 import sample_id,receipt
from contest_station_v9 import Tasks,Session,Receiver,LiveSurface,METHOD
from contest_audit_v9 import verify
from test_contest_station import need_error
from contest_view_v9 import PointView,Dashboard
from foreground_bundle_v9 import freeze,ply,audit,digest
from raw_surface_v9 import masks,DT
from types import SimpleNamespace
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import patch
import tempfile


def frame():
    g="near_vga"
    path=SIM/"objects_20261220_190040_397456"/g
    roster=inputs()
    f=decode(path,roster,g)[2]
    assert not f["calib_id"]
    # A synthetic, temporary calibration descriptor is required to exercise the
    # positive protocol case. The physical source and its identity header stay read-only.
    p=protocol.Profile(640,480,44,f["cfg_epoch"],bool(f["flags"]&16))
    lock=SimpleNamespace(cam=roster[g,11]["cam"],profile=p,signature=["fixture"]*3,check=lambda:None)
    f=dict(f,calib_id=44,flags=p.flags|1,seconds=1.,generation=0,raw=(path/"core_3.raw").read_bytes())
    return f,lock


def run():
    f,lock=frame()
    with tempfile.TemporaryDirectory(dir=SIM) as tmp:
        root=Path(tmp)
        s=Session(root,lock.profile,lock,"udp_gui",detector=METHOD)
        try:
            rx=Receiver(lock.profile)
            rx.receipts.append(receipt(f))
            rx.dec.counts["complete"]=1
            s.collect(rx)
            live=LiveSurface(lock,s)
            result=live.compute(f)
            assert result["found"]
            with patch("contest_station_v9.time.perf_counter",return_value=1.010):
                v=live.publish(live.key_for(0,f),f,result)
            region=freeze(f,v,lock)
            p=region.points
            y,x=p["v"],p["u"]
            assert all(np.array_equal(p[k],f[t][y,x]) for k,t in
                       [("q","disp_q"),("gray","left"),("conf","conf")])
            assert np.all(protocol.reliable(p["q"],p["conf"])) and not p.flags.writeable
            assert np.array_equal(np.frombuffer(ply(p).split(b"end_header\n",1)[1],DT),p)
            assert not {"dimensions_mm","volume_cm3","corners_xyz_mm"}&set(region.location)
            shift=dict(f,frame_id=4)
            need_error(lambda:region.check(shift,lock.cam),"different_foreground")
            need_error(lambda:freeze(shift,v,lock),"different_surface_frame")
            need_error(lambda:freeze(f,dict(v,found=False),lock),"missing_current_target")
            need_error(lambda:freeze(f,v,None),"missing_current_target")
            need_error(lambda:freeze(dict(f,dline=4),v,lock),"unsynchronized")
            need_error(lambda:freeze(dict(f,disp_q=np.zeros_like(f["disp_q"])),v,lock),"different_raster")
            need_error(lambda:freeze(dict(f,raw=f["raw"][:-7]),v,lock),"missing_original")
            need_error(lambda:freeze(f,dict(v,plane_d=0),lock),"location_support")
            need_error(lambda:region.check(f,dict(lock.cam,fx=599.0)),"different_foreground")
            for flag in (0,18):
                sl,m=masks(f["left"],f["right"],f["disp_q"],np.full_like(f["conf"],flag),lock.cam,v)
                assert all(not val.any() for val in m.values())
            dash=Dashboard(lock.cam)
            orbit=PointView()
            orbit.focus_samples(p,lock.cam)
            screen=orbit.draw(f,dash,simulation=True,observed=region)
            orbit.turn(.3,.1)
            rotated=orbit.draw(f,dash,simulation=True,observed=region)
            assert screen.shape==rotated.shape and np.count_nonzero(screen!=rotated)>500
            need_error(lambda:orbit.draw(shift,dash,observed=region),"different_foreground")
            need_error(lambda:orbit.draw(f,dash,observed=region,model={}),"mixed_surface")
            with ThreadPoolExecutor(max_workers=1) as pool:
                jobs=Tasks(pool,s,lock)
                jobs.bind(0)
                sample=(f,None,region)
                jobs.export(sample)
                action=jobs.export_job.result()
                jobs.poll(0,[f])
                jobs.export(sample)
                assert jobs.export_job is None and action["directory"]==region.name
            s.finish(rx,1.1,"")
        finally:
            s.log.close()
            s.events.close()
        a=verify(root)
        assert a["foreground_exports"]==1 and a["models"]==a["accepted_boxes"]==0
        folder=root/region.name
        for path in folder.iterdir():
            content=path.read_bytes()
            path.write_bytes(content+b"X")
            need_error(lambda:verify(root),"foreground_manifest" if path.name=="foreground.json" else "foreground_files")
            path.write_bytes(content)
        # Even a substituted vertex with recalculated file and manifest hashes
        # must fail against the original frame and the registered surface.
        cfg=json.loads((root/"profile.json").read_bytes())
        mp=folder/"foreground.json"
        old=mp.read_bytes()
        record=json.loads(old)
        cloud=folder/"foreground.ply"
        orig=cloud.read_bytes()
        changed=orig[:-1]+bytes([orig[-1]^1])
        cloud.write_bytes(changed)
        record["files"][cloud.name]=digest(changed)
        new=json.dumps(record).encode("utf8")
        mp.write_bytes(new)
        row=json.loads((root/"actions.jsonl").read_bytes().splitlines()[0])
        need_error(lambda:audit(root,dict(action,sha256=digest(new)),row,cfg,receipt(f)),"different_points")
        mp.write_bytes(old)
        cloud.write_bytes(orig)
        assert verify(root)==a
        print("PASS foreground",region.counts,"fitted",a["accepted_boxes"],"raw association, rotation and PLY reconstruction")


if __name__=="__main__":run()

