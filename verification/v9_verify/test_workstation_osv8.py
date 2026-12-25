"""Only private fixtures and the archived V9 RGMII bench stream. No socket, camera or GUI."""
from dev_cache import ctl,CACHE,np,json,sha,get
import cv2,zlib,sys,tempfile,time,contextlib,io
from unittest.mock import patch
from pathlib import Path
import workstation_osv8_v9 as ws

ROOT=ctl.ROOT
sys.path.append(str(ROOT/"verification/teammate_field_kit"))
import teammate_calib_capture as cc


def samples():
    raw=(ROOT/".sim_out/v9/chain_20261220_114737_573/chain.bin").read_bytes()
    assert len(raw)==480*1350
    result=[]
    for i in range(480):
        p=raw[i*1350:(i+1)*1350]
        assert zlib.crc32(p[8:-4])==int.from_bytes(p[-4:],"little")
        row=p[50:-4]
        assert ws.HEADER.unpack_from(row)==(b"OSV8",2,i,480,640,1)
        result.append(row)
    return result


def send(rx,rows,seq,now,issue=None):
    for i,row in enumerate(rows):
        payload=row[:4]+seq.to_bytes(4,"big")+row[8:]
        if i==40:
            if issue=="skip":continue
            if issue=="duplicate":rx.feed(payload,(ws.SOURCE,ws.PORT),now)
            if issue=="short":payload=payload[:-1]
            if issue=="test":payload=payload[:14]+bytes([0,2])+payload[16:]
        rx.feed(payload,(ws.SOURCE,ws.PORT),now)


def transport():
    rows=samples()
    rx=ws.Reader()
    rx.feed(rows[0],("127.0.0.1",1234),1.)
    for j in range(8):send(rx,rows,(0xfffffffc+j)&0xffffffff,1.+.033*j)
    gen,frames,stats=rx.read(1.24)
    assert len(frames)==8 and gen==0 and stats["accepted"]==8 and not stats["bad"] and frames[-1].number==3
    assert 30<stats["fps"]<31
    assert not frames[0].eyes.flags.writeable and rx.foreign==1
    exp=np.frombuffer(b"".join(p[16:] for p in rows),dtype="uint8").reshape(480,640,2)
    assert np.array_equal(frames[0].eyes[0],exp[:,:,0]) and np.array_equal(frames[0].eyes[1],exp[:,:,1])
    gui=ws.live_image(frames,stats,None,"PRIVATE RTL TEST")
    assert gui.shape==(632,1280,3) and np.array_equal(gui[160:300,:640,0],exp[103:243,:,0])
    flip=ws.Reader(swap=True)
    send(flip,rows,3,1.)
    assert np.array_equal(flip.read(1.05)[1][0].eyes,frames[0].eyes[::-1])
    send(rx,rows,5,1.28)
    gen,f,s=rx.read(1.29)
    assert gen==1 and len(f)==1 and s["missed"]==1
    send(rx,rows,5,1.31)
    assert rx.read(1.33)[1]==()
    j=6
    for issue in ["test","skip","short","duplicate"]:
        send(rx,rows,j,1.35+(j-6)*.03)
        assert len(rx.read(1.36+(j-6)*.03)[1])==1
        send(rx,rows,j+1,1.38+(j-6)*.03,issue)
        assert not rx.read(1.39+(j-6)*.03)[1]
        j+=2
    send(rx,rows,18,1.65)
    assert rx.read(1.69)[1] and not rx.read(2.5)[1]
    rx.expire(2.5)
    send(rx,rows,0,2.55)
    assert rx.read(2.56)[1][0].number==0


def check_calibration():
    with tempfile.TemporaryDirectory(prefix="osv8_gui_check_") as folder:
        p=Path(folder)
        with contextlib.redirect_stdout(io.StringIO()):cc._test_in(p)
        file=p/"calib_640x480.json"
        original=json.loads(file.read_text(encoding="utf-8-sig"))
        try:ws.Calibration(file)
        except ValueError:pass
        else:raise AssertionError("allowed wrong source mode")
        # These copies are produced in a private fixture only. They are not
        # copied into the capture tree and do not become field evidence.
        cal=dict(original,source_mode="osv8",swap_lr=False)
        for name in cal["used_pairs"]:
            m=p/(name[:-6]+".json")
            if m.exists():
                meta=json.loads(m.read_text(encoding="utf-8-sig"))
                m.write_text(json.dumps(dict(meta,source_mode="osv8",swap_lr=False)))
        file.write_text(json.dumps(cal))
        good=ws.Calibration(file)
        assert not good.swap and all(im.shape==(480,640) for im in good.ok)
        file.write_text(json.dumps(dict(cal,swap_lr=True)))
        try:good.rectify([])
        except ValueError as exc:assert "changed" in str(exc)
        else:raise AssertionError("accepted changed calibration")


def one_packet():
    meta=json.loads((CACHE/"near_vga/cases.json").read_text())["rows"][0]
    assert meta["info"]["scene"] in {s for s,_,_ in ctl.shapes()}
    l,r,q,cam=get("near_vga",meta)
    C={k:v for k,v in cam.items() if k!="conf_u8"}
    class Fixture:
        digest="TEMPORARY_TEST_ONLY"
        cam=C
        ok=[np.ones_like(l,dtype=bool),np.ones_like(l,dtype=bool)]
        @staticmethod
        def rectify(frames):return frames
    frames=[ws.Pair(i,1+i*.033,np.stack([l,r])) for i in range(8)]
    return frames,Fixture(),q,cam["conf_u8"]


def diagnostic():
    frames,cal,q,conf=one_packet()
    e,p,g=ws.calculate(frames[-1:],cal)
    assert not e["fpga_depth"] and "reject" in e and e["first"]==7 and e["pairs"]==1
    check=ws.cloud(q,conf,frames[-1].eyes[0],cal.cam)
    np.testing.assert_allclose(check[0],p)
    assert len(p)>1500 and np.array_equal(g,check[1])
    a=ws.point_image((dict(e,seconds=1.),p,g),.2)
    b=ws.point_image((dict(e,seconds=1.),p,g),-.2)
    assert a.shape==(680,1024,3) and np.mean(a!=b)>.01
    import stereo_v6_golden as gold
    import metrology_v9 as measure
    fail=dict(valid=True,publishable=False,plane_n=[0.,-.8,-.6],fit=dict(accepted=True,veto=["raw_depth"]))
    with patch.object(gold,"run_stereo_v6",return_value=dict(ref_q=q,ref_conf=conf)), \
         patch.object(measure,"measure_box_v9",return_value=fail) as solver:
        e,p,g=ws.calculate(frames,cal)
        assert "diagnostic_mm" not in e and e["veto"]==["raw_depth"]
        assert np.array_equal(solver.call_args.args[0],frames[0].eyes[0])
        shifted=frames[-1].eyes.copy()
        shifted[:,110:165,260:315]=0
        try:ws.calculate(frames[:-1]+[ws.Pair(7,1.231,shifted)],cal)
        except ValueError as exc:assert "motion" in str(exc)
        else:raise AssertionError("motion not rejected")
        assert solver.call_count==1
    jobs=ws.Jobs()
    try:
        assert "VERIFIED" in jobs.start(0,frames,None,8)
        assert "WAIT" in jobs.start(0,frames[1:],cal,8)
        with patch.object(ws,"calculate",return_value=({"last":7},None,None)):
            assert jobs.start(0,frames,cal,8)=="RUNNING"
            assert jobs.start(0,frames,cal,8)=="BUSY"
            jobs.pending.result(timeout=4)
            assert jobs.poll(1,True) is None
            jobs.start(1,frames,cal,1)
            jobs.pending.result(timeout=4)
            assert jobs.poll(1,False) is None
    finally:jobs.close()


if __name__=="__main__":
    transport()
    check_calibration()
    diagnostic()
    print("PASS V9 RGMII 480 rows, sequence wrap, fault guards, calibration seal, D96 Q6 cloud, motion and stale results")
