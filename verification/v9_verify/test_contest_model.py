"""Offline raw, cloud and fitted wireframe association; all synthetic scale labels stay in a temp directory."""
from test_contest_station import CAM,BOX,LOCK,synthetic,station,load,need_error
from contest_geometry_v9 import box_pose
from contest_station_v9 import Tasks,Receiver,Session,profile
from contest_audit_v9 import verify
from contest_record_v9 import sample_id,receipt
from contest_model_v9 import save_bundle
from check_contest_stream import SIM,SMOKE
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace
from pathlib import Path
import tempfile,json


def fixture(frames):
    return dict(source="OSC9",field_verified=False,calib_id=44,n=len(frames),first=frames[0]["frame_id"],
        last=frames[-1]["frame_id"],tick=frames[-1]["certificate"]["tick"],kind="box",superseded=False,
        dimensions_mm=[200.,130.,100.],volume_cm3=2600.,frame_keys=[sample_id(f) for f in frames],
        fingerprints=[f["crc32"] for f in frames],numeric="cached",**box_pose(BOX,CAM))


def test():
    test_lock=SimpleNamespace(**dict(vars(LOCK),signature=["test_1","test_2","test_3"]))
    with tempfile.TemporaryDirectory(dir=SIM) as staging,tempfile.TemporaryDirectory(dir=SIM) as run:
        d=Path(run)
        wire=(SIM/SMOKE/"1_310_0/frames.wire").read_bytes()
        burst=tuple(synthetic(r) for r in station(wire,load(),Path(staging)))
        s=Session(d,profile(test_lock),test_lock)
        rx=Receiver(profile(test_lock))
        for f in burst:rx.receipts.append(receipt(f))
        rx.dec.counts["complete"]=len(burst)
        s.collect(rx)
        with ThreadPoolExecutor(max_workers=1) as pool:
            tasks=Tasks(pool,s,test_lock)
            tasks.bind(0)
            tasks.export(None)
            assert tasks.export_job is None
            for sample in (burst[-1:],burst):
                fitted=fixture(sample)
                s.action(fitted)
                frozen=(sample[-1],fitted,sample)
                tasks.export(frozen)
                info=tasks.export_job.result(timeout=20)
                tasks.poll(0,burst)
                tasks.export(frozen)
                assert tasks.export_job is None and info["n"]==len(sample)
                m=d/info["directory"]
                assert len(list(m.glob("*.osc9")))==len(sample)
                edges=(m/"fit.obj").read_text().splitlines()
                assert sum(x.startswith("l ") for x in edges)==12 and sum(x.startswith("v ") for x in edges)==8
                assert not any(x.startswith("f ") for x in edges)
                solid=(m/"inferred.obj").read_text().splitlines()
                assert sum(x.startswith("f ") for x in solid)==6
                assert (m/"surface.ply").is_file() and info["surface"]["vertices"]<=info["points"]
                page=(m/"view.html").read_bytes()
                assert b'"simulation":true' in page and b'__OSC9_DATA__' not in page
            need_error(lambda:save_bundle(s,burst[1:],fitted,test_lock),"model_burst")
            need_error(lambda:save_bundle(s,burst,dict(fitted,superseded=True),test_lock),"no_frozen_fit")
        s.finish(rx,burst[-1]["seconds"]+.03,"")
        receipt_sum=verify(d)
        assert receipt_sum["models"]==2 and receipt_sum["accepted_boxes"]==2
        assert receipt_sum["source"]=="offline_test" and not receipt_sum["field_accuracy_verified"]
        for file in ("fit.obj","observed.ply","surface.ply","inferred.obj","view.html",next(m.glob("*.osc9")).name,"model.json"):
            path=m/file
            original=path.read_bytes()
            path.write_bytes(original[:-1]+bytes([original[-1]^255]))
            need_error(lambda:verify(d),"model_manifest" if file=="model.json" else "model_content")
            path.write_bytes(original)
        assert verify(d)==receipt_sum
    print("PASS 1 + 8 frame fits, 9 original rasters, raw Q6 cloud reprojection, OBJ edges, duplicate and corrupt file rejection")


if __name__=="__main__":test()
