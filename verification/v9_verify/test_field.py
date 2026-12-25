"""Read RTL output and exercise acquisition under a private TemporaryDirectory."""
import io,contextlib,json,site,sys,tempfile,struct,time,zlib
from pathlib import Path
from unittest.mock import patch
import numpy as np
sys.path.append(site.getusersitepackages())
import cv2
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"verification/teammate_field_kit"))
from stereo_source import StereoSource,burst_metadata,write_png
import osv8_source as cap
import teammate_box_capture as bc
import teammate_calib_capture as cc
import verify_dataset_integrity as audit


raw=(ROOT/".sim_out/v8/chain_20261219_215244_717/chain.bin").read_bytes()
assert len(raw)==480*1350
rows=[]
for i in range(480):
    f=raw[i*1350:(i+1)*1350]
    assert zlib.crc32(f[8:-4])==int.from_bytes(f[-4:],"little")
    rows.append(f[50:-4])
class Source:
    def __init__(self,fault=None):
        self.fault=fault
        self.count=-1
    def recvfrom(self,n):
        k=self.count
        self.count+=1
        frame,row=divmod(k,480)
        s=(frame+0xfffffffd+(1 if self.fault=="gap" and frame==2 else 0))&0xffffffff
        data=rows[row][:4]+struct.pack(">I",s)+rows[row][8:]
        if k==243:
            if self.fault=="missing":return self.recvfrom(n)
            if self.fault=="repeat":self.count-=1;self.fault=None
            if self.fault=="pattern":data=data[:14]+b"\x00\x02"+data[16:]
            if self.fault=="short":data=data[:-1]
        return data,(cap.SOURCE,cap.PORT)


for fault in ("missing","repeat","pattern","short","gap"):
    try:cap.receive_burst(Source(fault),8,2)
    except ValueError:pass
    else:raise AssertionError(fault)
frames=cap.receive_burst(Source(),8,2)
swap=cap.receive_burst(Source(),4,2,True)
assert np.array_equal(swap[0]["cam2"],frames[0]["cam1"])
assert not np.array_equal(swap[0]["cam1"],frames[0]["cam1"])
assert frames[3]["frame_id"]==0
assert all(f["skew_ms"] is None for f in frames)
with tempfile.TemporaryDirectory() as folder:
    d=Path(folder)
    numbered=d/"in";numbered.mkdir()
    for i,f in enumerate(frames):
        for eye,index in (("L",1),("R",2)):
            write_png(numbered/f"{eye}_{i:02}.png",f[f"cam{index}"])
    for eye in "LR":write_png(numbered/f"{eye}_mean8.png",np.zeros_like(frames[0]["cam1"]))
    pair,err=StereoSource(mode="dir",watch_dir=numbered).grab_frames(8,2)
    assert not err and len(pair)==8
    report=burst_metadata(pair,"dir",False)
    assert report["source_ids"]==[None]*8 and report["skew_ms_median"] is None
    assert report["ae_locked_all"] is None and report["flip_hw_all"] is None
    out=d/"boxes_640x480"
    prompts=["1","1","500","509","normal","125 45 80","2","10","25","test","","q"]
    with patch.object(sys,"argv",["bc","--mode","osv8","--out-dir",str(out)]), \
         patch.object(cap,"grab",return_value=frames),patch("builtins.input",side_effect=prompts), \
         contextlib.redirect_stdout(io.StringIO()):
        bc.main()
    meta,=out.glob("*/meta.json")
    obj=json.loads(meta.read_text(encoding="utf-8"))
    assert obj["source_ids"]==[f["frame_id"] for f in frames] and obj["dist_true_mm"]==509
    assert obj["ae_locked_all"] is None and obj["skew_ms_median"] is None
    assert obj["flip_hw_all"] is None and obj["app_crc_checked"] is False
    assert len(list(meta.parent.glob("*.png")))==19
    _,reports=audit.audit_captures(d)
    assert reports[0]["cases"][0]["ok"]
    # A moved hand in a middle frame cannot pass the end-to-end stillness gate.
    moved=[dict(f) for f in frames]
    moved[4]["cam2"]=np.zeros_like(moved[4]["cam2"])
    with patch.object(sys,"argv",["bc","--mode","osv8","--out-dir",str(out)]), \
         patch.object(cap,"grab",return_value=moved),patch("builtins.input",side_effect=prompts), \
         contextlib.redirect_stdout(io.StringIO()):
        bc.main()
    assert len(list(out.glob("*/meta.json")))==1
    cub=d/"calib_640x480_tmp"
    with patch.object(sys,"argv",["cc","--mode","osv8","--out-dir",str(cub),"--square-mm","18"]), \
         patch.object(cap,"grab",return_value=swap),patch("builtins.input",side_effect=["","d","","q"]), \
         patch.object(cc,"detect_pair_corners",return_value=(True,None,None,"ok")), \
         patch.object(cc,"zone_index",return_value=(0,1,.4,.4,.6)),contextlib.redirect_stdout(io.StringIO()):
        cc.main()
    assert (cub/"pair_00.excluded").is_file()
    assert all((cub/name).is_file() for name in ["pair_00_L.png","pair_00_R.png","pair_01_L.png","pair_01_R.png"])
    assert (cub/"pair_01.json").is_file()
print("PASS simulated wire to field kit, burst wrap, faults, unknown telemetry, motion veto, no overwrite")

