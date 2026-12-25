"""Offline OSV9 receiver tests. All stimuli are RTL or disposable fixtures."""
import json,sys,time,contextlib,tempfile,io,hashlib
from unittest.mock import patch
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"software/host_pc"))
import workstation_depth_v9 as ui
import teammate_calib_capture as cc
import build_depth_profile as compiler
import calibration_pack_v9 as cp
import numpy as np
from check_depth_wire import packets,HEAD,SOURCE
from udp_depth_v9 import Profile
LOG=ROOT/".sim_out/v9/depth_20261220_130023_940"
PROOF=ROOT/"verification/board_test_kit/results_v9/depth_proof_20261220_130826_941533.json"

def refused(fn,what=""):
    try:fn()
    except ValueError as exc:
        if what:assert what in str(exc),exc
        return
    raise AssertionError("bad sample accepted "+what)

def send(rx,payloads,start):
    for i,packet in enumerate(payloads):rx.ingest(packet,SOURCE,start+i*.000025)

def test_wire():
    reference=json.loads(PROOF.read_text())
    for case in reference["tests"]:
        name="%d_%d_%d"%(case["frames"],case["skew"],case["mode"])
        data=(LOG/name/"frames.wire").read_bytes()
        assert hashlib.sha256(data).hexdigest()==case["wire_sha256"]
        rows=list(packets(data)) if data else []
        rx=ui.Rx(Profile())
        send(rx,rows,1.)
        ep,frames,fps,counts=rx.read(1.+len(rows)*.000025)
        assert counts.get("complete",0)==len(case["wire_frames"])
        if case["mode"]==0:
            assert [f["frame_id"] for f in frames]==[1,2,3] and 33<fps<34
            assert all(f["raw"]==(LOG/name/f"core_{i+1}.raw").read_bytes() for i,f in enumerate(frames))
            image=ui.render(Profile(),frames,fps,counts,False,"fixture")
            mono=ui.render(Profile(),frames,fps,counts,True,"fixture")
            assert image.shape==mono.shape==(632,1280,3) and np.mean(image!=mono)>.16
            np.testing.assert_array_equal(mono[115:537,640:,0],frames[-1]["right"][58:])
            q=frames[-1]["disp_q"]
            old=np.where(q<1024,q>>3,np.where(q<3072,96+(q>>5),144+(q>>6))).clip(0,255)
            expected=ui.cv2.applyColorMap(old.astype("u1"),ui.cv2.COLORMAP_TURBO)
            expected[(q==65535)|(q==0)]=0
            np.testing.assert_array_equal(image[115:537,640:],expected[58:])
            assert len(rx.read(frames[-1]["seconds"]-1e-6)[1])==3
            refused(lambda:ui.snapshot(frames,None),"calibrated")
            assert not rx.read(1.8)[1]
            saved=frames[0]
            payload=rows[:1200]
        elif case["mode"] in (1,2):
            assert len(frames)==2 and ep>0 and [f["frame_id"] for f in frames]==[3,4]
            assert counts["incomplete"]==1
        else:assert not frames
    rx=ui.Rx(Profile())
    send(rx,payload,2)
    assert rx.read(2.1)[1]
    rx.ingest(payload[0][:-1],SOURCE,2.11)
    assert rx.read(2.11)[1]==()
    rx.ingest(None,None,2.8)
    send(rx,payload,3.)
    assert rx.read(3.1)[1]
    rx.ingest(None,None,3.9)
    assert rx.read(3.9)[1]==()
    rx=ui.Rx(Profile(swap=True))
    send(rx,payload,4.)
    assert not rx.read(4.1)[1]
    assert rx.dec.counts["metadata"]==1200
    return saved

def calibrated(private,sample):
    kit=private/"verification/teammate_field_kit"
    sandbox=kit/"captures/calib_640x480_only_test"
    sandbox.mkdir(parents=True)
    with contextlib.redirect_stdout(io.StringIO()):cc._test_in(sandbox)
    file=sandbox/"calib_640x480.json"
    data=json.loads(file.read_text(encoding="utf-8-sig"))
    assert data["source_mode"]!="osv8"
    with patch.object(cp,"KIT",kit),patch.object(ui,"KIT",kit),patch.object(compiler,"ROOT",private):
        # The production code has no fixture bypass. All modifications stay under the temporary root.
        for item in data["used_pairs"]:
            path=sandbox/(item[:-6]+".json")
            if path.is_file():
                meta=json.loads(path.read_text(encoding="utf-8-sig"))
                path.write_text(json.dumps(dict(meta,source_mode="osv8",swap_lr=False)))
        data.update(source_mode="osv8",swap_lr=False)
        file.write_text(json.dumps(data))
        report=private/"mock_audit.md"
        report.write_text(f"`{sandbox.name}` **PASS**")
        name=private/"depth_profile.json"
        with contextlib.redirect_stdout(io.StringIO()):compiler.write_profile(private,*compiler.checked(file,report,117,64))
        cal=ui.ProfileLock(name,file,report)
        assert cal.profile.epoch==117 and not cal.profile.swap
        refused(lambda:ui.snapshot([sample],cal),"camera_id_or_sync")
        fixture=[dict(sample,seconds=1+i*.033,frame_id=i+10,cfg_epoch=117,
                      flags=cal.profile.flags|1,calib_id=cal.profile.calib_id) for i in range(8)]
        result,p,g=ui.snapshot(fixture[:1],cal)
        assert result["fpga_depth"] and result["source"]=="OSV9" and len(p)>1000 and "diagnostic_mm" not in result
        assert ui.point_image((result,p,g),0.).shape==(680,1024,3)
        refused(lambda:ui.snapshot(fixture[:-1]+[dict(fixture[-1],frame_id=19)],cal),"gap")
        refused(lambda:ui.snapshot(fixture[:-1]+[dict(fixture[-1],generation=10)],cal),"gap")
        shifted=sample["left"].copy()
        shifted[210:310,200:400]=0
        import metrology_v9 as mv
        with patch.object(mv,"measure_box_v9",return_value=dict(valid=False,reject_reason="veto")) as call:
            refused(lambda:ui.snapshot(fixture[:-1]+[dict(fixture[-1],left=shifted)],cal),"motion")
            assert not call.called
            meta,p,g=ui.snapshot(fixture,cal)
            assert meta["reject"]=="veto" and "diagnostic_mm" not in meta and call.call_count==1
            q=call.call_args.args[2]
            assert np.all((q==65535)|(q==sample["disp_q"]))
        out=json.loads(name.read_text())
        out["wire_id"]^=1
        name.write_text(json.dumps(out))
        refused(cal.check,"restart_after_profile_change")
        refused(lambda:ui.ProfileLock(name,file,report),"mismatch")

if __name__=="__main__":
    sample=test_wire()
    with tempfile.TemporaryDirectory(prefix="osv9_fixture_") as d:calibrated(Path(d),sample)
    print("PASS FPGA depth monitor, decoder, stale, veto, independent physical profile, loss and static fusion")
