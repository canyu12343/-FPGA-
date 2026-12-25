"""Offline synthetic tests only. No device access, results never enter blind data."""
import sys, json, tempfile, struct
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
import measure_burst_v8 as m
from calibrate_v8 import fit
from status_io_v8 import parse
from udp_cam_v8 import Frames, link_gate
counts=Frames().counts
counts["complete"]=900
assert link_gate(counts,30,30,30,False)
assert not link_gate(counts,30,12,30,False)
for key in set(counts)-{"complete"}:
    assert not link_gate({**counts,key:1},30,30,30,False)
assert not link_gate({**counts,"complete":500},30,30,30,False)
import numpy as np
import cv2
cv2.setNumThreads(1)
K=np.array([[586.,0,320],[0,586.,240],[0,0,1.]])
model=np.zeros((54,3),np.float32)
model[:,:2]=np.mgrid[:9,:6].T.reshape(-1,2)*18
rng=np.random.default_rng(41)
views=[]
for i in range(20):
    t=np.array([rng.uniform(-120,-20),rng.uniform(-80,-10),rng.uniform(350,600)])
    R=rng.uniform(-.35,.35,size=3)
    views.append(tuple(cv2.projectPoints(model,R,t-[offset,0,0],K,None)[0] for offset in (0,30.4)))
cal=fit(views,(9,6),18)
assert cal["valid"] and abs(cal["baseline_mm"]-30.4)<.01 and cal["p95_vertical_px"]<.005
assert not fit([(r,l) for l,r in views],(9,6),18)["valid"]
pkt=struct.pack("<2sBBIihHI",b"\xa5\x38",223,0,17,-1930,-1,3,0)
data=bytearray(b"xyz"+pkt[:8])
assert list(parse(data))==[]
data+=pkt[8:]
assert list(parse(data))[0]["gigabit"] and not data
with tempfile.TemporaryDirectory() as tmp:
    p=Path(tmp)
    a=rng.integers(0,255,(480,640),dtype=np.uint8)
    for seq in range(8):
        assert cv2.imwrite(str(p/f"{seq}_L.png"),a)
        assert cv2.imwrite(str(p/f"{seq}_R.png"),np.roll(a,-20,axis=1))
    f=p/"frames.json"
    f.write_text(json.dumps(list(range(8))))
    for mode,accepted in [(2,True),(1,False),(1,True)]:
        (p/"link.json").write_text(json.dumps(dict(mode=mode,accepted=accepted)))
        if mode!=1 or not accepted:
            try:m.read_burst(p)
            except ValueError:pass
            else:raise AssertionError("test or failed capture accepted")
    raw=m.read_burst(p)
    images,masks,cam=m.rectify(raw,cal)
    (l,r),motion=m.static_pair(images)
    assert l.shape==(480,640)
    images[4,0,10:120,10:120]=0
    try:m.static_pair(images)
    except ValueError:pass
    else:raise AssertionError("motion accepted")
    q=np.full_like(a,20*64,dtype=np.uint16)
    q[0,:2]=[0,65535]
    assert m.cloud(p/"check.ply",q,l,cam)==640*480-2
    if "--full" in sys.argv:
        # A frontoparallel textured plane has no measured box. Never invent one.
        import subprocess
        (p/"cal.json").write_text(json.dumps(cal))
        proc=subprocess.run([sys.executable,"-s","-B","-X","utf8",m.__file__,str(p),str(p/"cal.json"),str(p/"out")])
        info=json.loads((p/"out"/"measurement.json").read_text())
        assert proc.returncode==1 and not info["measurement"]["valid"]
        assert info["vertices"]>200000
        d=np.load(p/"out"/"cpu_q6.npy")
        assert abs(float(np.median(d[40:-40,120:-40]))/64-20)<.1
        print("PASS VGA D96 CPU full pipeline, known disparity, empty-scene rejection")
    f.write_text(json.dumps([0,1,2,3,4,5,7,8]))
    try:m.read_burst(p)
    except ValueError:pass
    else:raise AssertionError("gap accepted")
print("PASS synthetic 20 pose fit, swapped eyes, UART framing, burst/gaps, motion and cloud")

