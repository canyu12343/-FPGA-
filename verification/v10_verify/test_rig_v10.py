"""Exercise a relocated kit on generated stereo scenes. No camera, bind,
hardware download, production images, or read of any actual blind material.
"""
from physical_profile_v10 import ROOT,Path,fixed,sys,np,json,signature
import shutil,contextlib,io,tempfile
from unittest.mock import patch
import metric_wire_fixture_v10 as fixture
def fails(f,*a):
    try:f(*a)
    except (ValueError,TypeError,OSError,KeyError):return
    raise AssertionError("accepted invalid data")
def run():
    dest=ROOT/".sim_out/v10"
    dest.mkdir(exist_ok=True,parents=True)
    assert dest==dest.resolve()
    with tempfile.TemporaryDirectory(dir=dest,prefix="kit_test_") as folder:
        d=Path(folder).resolve()
        assert d.parent==dest
        kit=Path("verification/teammate_field_kit")
        binding=kit/"same_rig/binding.json"
        archive=kit/"teammate_field_kit.zip"
        files=json.loads((ROOT/binding).read_bytes())["files"]
        for k in [binding,archive,*files]:
            assert (d/k).resolve().is_relative_to(d)
            (d/k).parent.mkdir(parents=True,exist_ok=True)
            shutil.copyfile(ROOT/k,d/k)
        sys.path[:0]=[str(d/kit/"same_rig"),str(d/kit)]
        import field,rig_view,rig_audit,teammate_box_capture as sessions,osv8_source as src
        assert field.ROOT==d and sessions.KIT_DIR==d/"verification/teammate_field_kit"
        cfg,v=field.manifest()
        sbit=field.bitstream(cfg)
        assert fixed(sbit)==cfg["sram_sha256"]
        sbit.write_bytes(b"corrupt")
        fails(field.bitstream,cfg)
        assert sbit.read_bytes()==b"corrupt"
        (d/archive).write_bytes(b"not the original")
        fails(field.bitstream,cfg)
        print("PASS relocated OSV8 release and deterministic hashes")
        bit_ok="Cable index 0\nPG2L200H\nThis device configure situation\ncfg_scan_chain successfully\n"
        field.assess(bit_ok,False)
        fails(field.assess,bit_ok,True)
        fails(field.assess,bit_ok+bit_ok,False)
        fails(field.assess,bit_ok+"E: invalid\n",False)
        field.assess(bit_ok+"cfg_program successfully\nThe done bit is 1\n",True)
        with patch("builtins.input",return_value="cancel"),patch.object(field,"programmer",return_value=Path("no-device")),patch.object(field,"bitstream",return_value=d/"ok.sbit"),patch("subprocess.run",side_effect=AssertionError("programmer invoked")):
            field.program(cfg)
        img=fixture.canvas(v,"near")
        l,r=img[:,:,0].copy(),img[:,:,1].copy()
        a=rig_view.check(l,r,v);b=rig_view.check(r,l,v);c=rig_view.check(l,np.roll(r,6,axis=0),v)
        print("SYNTHETIC quick check",a,b["status"],c["status"])
        assert a["status"]=="OK" and b["status"]=="EYE_ORDER" and c["status"]=="REVIEW"
        assert rig_view.check(np.zeros_like(l),np.zeros_like(l),v)["status"]=="INSUFFICIENT"
        fails(rig_view.check,l[:,::2],r,v)
        class Rows:
            def __init__(self,offset=0,bad=False):self.i=0;self.add=offset;self.bad=bad
            def recvfrom(self,n):
                seq,y=divmod(self.i,480);self.i+=1
                if self.bad and self.i==8:y=6
                hd=src.HEADER.pack(b"OSV8",(0xfffffffd+seq+self.add*12)&0xffffffff,y,480,640,1)
                return hd+(img[y]^self.add).tobytes(),(src.SOURCE,src.PORT)
        fails(src.receive_burst,Rows(bad=True),8,3)
        frame=src.receive_burst(Rows(),8,3)
        assert np.array_equal(frame[0]["cam1"],l) and np.array_equal(frame[-1]["cam2"],r)
        i=iter([0,1,2])
        def get(n,timeout,swap):return src.receive_burst(Rows(next(i)),n,timeout,swap)
        inputs=["2","500","","","28","",
                "1","1","500","513","normal","168 87 96","1","35","28","DEV_TEST","",
                "1","2","1000","1002","normal","165 83 95","1","45","28","PRIVATE_SENTINEL","","q"]
        with contextlib.redirect_stdout(io.StringIO()),patch.object(src,"grab",side_effect=get),patch("builtins.input",side_effect=inputs),patch.object(sys,"argv",["teammate_box_capture.py","--mode","osv8"]):
            sessions.main()
        boxes=d/"verification/teammate_field_kit/captures/boxes_640x480"
        assert len(list(boxes.glob("*/meta.json")))==3
        print("PASS 8-pair OSV8 rows, ID rollover, duplicate rejection, real input prompts and writers")
        def guard(event,args):
            if event=='open' and ('PRIVATE_SENTINEL' in str(args[0]) or "manifest_summary" in str(args[0]) or "box_blind_eval_" in str(args[0])):
                raise AssertionError("touched blind material "+str(args[0]))
        sys.addaudithook(guard)
        out,report=rig_audit.audit(d,cfg)
        public=out.read_text(encoding="utf8")
        assert out.parent==d/kit/"submissions" and "PARTIAL" in public and "Refs #1" in public
        assert not any(s in public for s in ("PRIVATE_SENTINEL","DEV_TEST","meta.json","blind_eval","513","1002","box_dev","/captures","manifest"))
        info=json.loads((report/"index.json").read_bytes())
        assert info["status"]=="PARTIAL" and info["counts"]==dict(near=1,empty=1)
        assert len(info["cases"])==2 and info["blind_evaluated"] is False
        hashes=json.loads((report/"DEV_FILES_SHA256.json").read_bytes())
        assert len(hashes)==40 and not any("blind" in k for k in hashes)
        assert all(signature((d/k).read_bytes())==value for k,value in hashes.items())
        print("PASS dev and empty only, no blind metadata opened, SHA-256 verified")
        dev=next(boxes.glob("box_dev_tune_*"))
        q=dev/"meta.json"
        original=json.loads(q.read_bytes())
        for bad in (dict(source_ids=[1]*8),dict(swap_lr=True),dict(distance_measured=False),dict(split="blind_eval")):
            q.write_text(json.dumps(dict(original,**bad)))
            fails(rig_audit.case,dev,False)
        q.write_text(json.dumps(original))
        (dev/"L_00.png").write_bytes(b"not an image")
        fails(rig_audit.case,dev,False)
        (d/kit/"same_rig/calib_640x480.json").write_bytes(b"{}")
        fails(field.manifest)
        print("PASS malformed frame, split, order, ruler, PNG and calibration checks")
    print("PASS field entry in isolated checkout, synthetic data only")
if __name__=="__main__":run()
