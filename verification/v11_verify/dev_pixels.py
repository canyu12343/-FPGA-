"""Replay the sealed TRAIN observations only. No truth or split IDs enter a solver."""
from pathlib import Path
import os, sys, json, hashlib, time, re
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(1,str(ROOT/"verification/v10_verify"))
from train_io import INPUT_SHA, INDEX, SIM, OUT, sha, image, get, store, require, stamp, dump, np, cv2

RTL = SIM/"rtl_pairs_20261221_140039_092"
HD_INDEX = "bf57bdf4248079730864ccbeac8333fbd6b40d50b315d887437ec3eb3c69c00f"
HD_LOG = "9cea32f4aa1e725189ae15d2ad2df474e2c805cfccac76fe84d151b8c18b1d22"
WORK = ROOT/".sim_out/v11"
RESULTS = ROOT/"board_test_kit/results_v11"
CAL_KEYS = {"fx","fy","cx","cy","baseline_mm","d_cx"}

def observations(group):
    """The yielded ID stays with the harness. All four sensor planes are read-only."""
    if group == "vga":
        require(sha(INDEX)==INPUT_SHA,"TRAIN inputs changed")
        data = get(INDEX)
        require(len(data)==572, "VGA count")
        for i in range(572):
            record = data[str(i)]
            yield i,record["raw"],record["cal"],image(record["raw"])
    elif group == "rtl":
        info = RTL/"index.json"
        report = OUT/(RTL.name+".json")
        require(sha(info)==HD_INDEX and sha(report)==HD_LOG,"RTL source or replay changed")
        a,b = get(info),get(report)
        require(all(t["train_only"] and not t["physical"] for t in (a,b)), "TRAIN only")
        require(len(a["rows"])==len(b["samples"])==84,"RTL replay count")
        for i,(r,s) in enumerate(zip(a["rows"][:82],b["samples"][:82],strict=True)):
            j=i+1
            require(r["frame"]==s["seq"]==j and (("control" in r)==(i>=80)),"bad frame")
            data = (RTL/f"depth_{j:03d}.bin").read_bytes()
            n = 720*1280
            require(len(data)==6*n and hashlib.sha256(data).hexdigest()==s["sha"],"RTL plane hash")
            def plane(z,dtype="u1"):
                return np.frombuffer(data,dtype,n,z*n).reshape(720,1280)
            cam=r.get("cam",a["rows"][0]["cam"])
            yield i,s["sha"],cam,(plane(0),plane(1),plane(2,"<u2"),plane(4))
    else:
        raise ValueError("only frozen vga or rtl development inputs")

def cam_ok(a,c):
    require(set(c)==CAL_KEYS and len(a)==4 and a[0].shape in ((480,640),(720,1280)),"sensor shape")
    for x,k in zip(a,("u1","u1","<u2","u1"),strict=True):
        require(x.shape==a[0].shape and x.dtype==np.dtype(k),"unexpected image format")
        x.flags.writeable=False

def stamp_sources():
    files=[Path(__file__),Path(__file__).with_name("contest_replay.py"),Path(__file__).parents[1]/"v10_verify/train_io.py"]
    files+=list((ROOT/"software/host_pc").glob("*.py"))
    for p in ("geometry_v10",):
        files.extend((ROOT/"software/host_pc"/p).glob("*.py"))
    return {p.relative_to(ROOT).as_posix():sha(p) for p in files}
