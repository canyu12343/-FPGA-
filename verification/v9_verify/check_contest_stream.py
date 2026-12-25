"""Verify all bytes from the contest top, including physical framing and raw alignment."""
from test_contest_receiver import packets,protocol,ROOT,PEER
from report_io import directory,verify_files,text,sha
import json,re,sys
import numpy as np
BOARD=ROOT/"hardware/pds_board_vga64/contest_v9"
SIM=ROOT/".sim_out/v9"
PREV=SIM/"depth_20261220_130023_940"
SMOKE="contest_20261220_145654_101"
BENCH=ROOT/"verification/v9_verify"


def inputs(folder):
    sources=[ROOT/k for k in text(BOARD/"sources.txt").splitlines() if not re.search(
            r"/(io_clocks_v8|ov5640_dual_init_sync|vts_servo_fine_v9|phy_v8)\.v$",k)]
    sources.extend([BOARD/"sources.txt",BENCH/"tb_contest_stream_v9.sv",BENCH/"sim_contest_stream_v9.cpp",
                    BENCH/"run_contest_stream.ps1",BENCH/"build_depth_profile.py",ROOT/"software/host_pc/calibration_pack_v9.py",
                    ROOT/"verification/sim_python/calib_and_lut.py"])
    return verify_files(folder,sources,[folder/"src"/k for k in ("depth_profile.vh","depth_profile.json","grid_boot.hex")])


def load(name=SMOKE):
    d=directory(name,"contest")
    inputs(d)
    assert text(d/"status.txt").strip()=="failed=0"
    case=d/"1_310_0"
    run=text(case/"run.log")
    assert "PASS integrated OSC9" in run and "FAIL" not in run
    assert sha(d/"stimulus.bin")==sha(PREV/"stimulus.bin")
    wire=(case/"frames.wire").read_bytes()
    assert len(wire)==1600*1494
    src=np.fromfile(d/"stimulus.bin",dtype=np.uint8).reshape(3,2,480,640)[0].astype("i")
    expected=((src&248)+(src>>5)+(src&252)+(src>>6))//2
    dec=protocol.Decoder()
    frames=[]
    for j,p in enumerate(packets(wire)):
        f=dec.push(p,PEER,.004+.030*j/1600)
        if f is not None:frames.append(f)
    assert dec.counts=={"complete":1},dec.counts
    f,=frames
    assert np.array_equal(f["raw_left"],expected[0]) and np.array_equal(f["raw_right"],expected[1])
    assert f["raw"]==(case/"core_1.raw").read_bytes()
    old=(PREV/"3_3100_0/core_1.raw").read_bytes()
    assert np.frombuffer(f["raw"],dtype="u1").reshape(-1,7)[:,2:].tobytes()==old
    assert not f["calib_id"] and not f["certificate"]["found"]
    assert f["certificate"]["alert_ms"]<=50
    return f


if __name__=="__main__":
    f=load(*sys.argv[1:])
    print("PASS OSC9 raw L/R, rectified L/R, Q6, confidence, 307200 tuples, 1600 FCS, certificate")
    print(json.dumps(f["certificate"],sort_keys=True))
