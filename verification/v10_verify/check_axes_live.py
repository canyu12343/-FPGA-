"""Inspect vertical alignment on the live two-eye preview, without calibration.

This diagnostic never solves depth, changes camera parameters, estimates
object dimensions, exports feature positions or stores images. Optical keypoint
agreement on unrectified images is neither a calibration nor an accuracy test.
"""
import os,sys,hashlib,json,time,socket
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
for name in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS"):os.environ[name]="1"
sys.path.insert(0,str(ROOT/"software/host_pc"))
from udp_cam_v8 import Frames,SOURCE,PORT,W,H
from workstation_depth_v9 import cv2,np
cv2.setNumThreads(1)

def vertical(image):
    if image.shape!=(H,W,2) or image.dtype!=np.uint8:raise ValueError("wrong camera raster")
    orb=cv2.ORB_create(nfeatures=1000,edgeThreshold=19,nlevels=5,fastThreshold=13)
    matcher=cv2.BFMatcher(cv2.NORM_HAMMING)
    a,b=[orb.detectAndCompute(np.ascontiguousarray(image[:,:,i]),None) for i in (0,1)]
    summary=dict(usable=False,features=[len(a[0]),len(b[0])])
    if min(summary["features"])<24:return dict(summary,reason="low_texture")
    def best(x,y):
        return {m.queryIdx:m.trainIdx for m,n in matcher.knnMatch(x,y,k=2)
                if m.distance<.72*n.distance and m.distance<=54}
    ab,ba=best(a[1],b[1]),best(b[1],a[1])
    pairs=[(a[0][i],b[0][j]) for i,j in ab.items() if ba.get(j)==i]
    summary['matches']=len(pairs)
    if len(pairs)<24:return dict(summary,reason="few_mutual_matches")
    def tiles(i):return len({(int(z[i].pt[0]*4/W),int(z[i].pt[1]*3/H)) for z in pairs})
    summary['coverage_cells']=[tiles(j) for j in (0,1)]
    if min(summary['coverage_cells'])<4:return dict(summary,reason="clustered_points")
    # No rejection based on vertical distance. Keep both signs and tails.
    delta=np.asarray([p.pt[1]-q.pt[1] for p,q in pairs])
    rotation=np.asarray([np.deg2rad(p.angle-q.angle) for p,q in pairs])
    ctr=float(np.median(delta))
    summary.update(usable=True,vertical_l_minus_r_px=ctr,
                   vertical_abs_p50_px=float(np.median(abs(delta))),vertical_abs_p90_px=float(np.quantile(abs(delta),.9)),
                   vertical_mad_px=float(np.median(abs(delta-ctr))),within_one_px=float(np.mean(abs(delta)<=1.)),
                   orientation_agreement=float(np.median(np.cos(rotation))))
    return summary

def selftest():
    rng=np.random.default_rng(90123)
    zero=np.zeros((H,W,2),'u1')
    assert not vertical(zero)["usable"]
    base=cv2.GaussianBlur(rng.integers(0,256,(H,W),dtype='u1'),(3,3),.9)
    for offset in (-17,-4,0,6,19):
        other=cv2.warpAffine(base,np.float32([[1,0,-11],[0,1,-offset]]),(W,H))
        a=vertical(np.stack((base,other),axis=2))
        assert a["usable"] and abs(a["vertical_l_minus_r_px"]-offset)<.25 and a["orientation_agreement"]>.98
    b=vertical(np.stack((base,base[::-1,::-1]),axis=2))
    assert b['usable'] and b["orientation_agreement"]<-.97
    print("PASS 5 offsets, flat, 180 deg")

def run(folder,seconds):
    if (folder.parent.parent!=ROOT/"board_test_kit/results_v10" or not folder.parent.name.startswith("wired_")
        or not 10<=seconds<=120):raise ValueError("scope")
    folder.mkdir()
    cv2.setRNGSeed(3093)
    counts=Frames()
    start=time.perf_counter()
    first=last=None
    measurements=[]
    plan=0.
    with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        sock.bind(("",PORT))
        sock.settimeout(.1)
        start=time.perf_counter()
        while time.perf_counter()-start<seconds:
            try:p,peer=sock.recvfrom(2048)
            except socket.timeout:continue
            if peer!=(SOURCE,PORT):continue
            evt=counts.push(p)
            if evt is None:continue
            seq,b=evt
            last=time.perf_counter()-start
            if first is None:first=last
            if last>=plan:
                plan=int(last)+1
                row=vertical(np.frombuffer(b,dtype='u1').reshape(H,W,2))
                row.update(frame_id=seq,elapsed=last)
                measurements.append(row)
                print(seq,round(last,2),row.get("matches"),row.get("vertical_l_minus_r_px"),flush=True)
        elapsed=time.perf_counter()-start
    ok=[d for d in measurements if d["usable"]]
    fields=["matches","vertical_l_minus_r_px","vertical_abs_p50_px","vertical_abs_p90_px",
            "within_one_px","orientation_agreement"]
    med={f:float(np.median([r[f] for r in ok])) for f in fields} if ok else {}
    report=dict(opencv=cv2.__version__,code=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                source="OSV8 real raw",protocol_crc=False,paired_only=True,calibration=False,metric=False,
                fps=(counts.counts["complete"]-1)/(last-first) if first!=last else None,
                elapsed=elapsed,counts=counts.counts,n=len(measurements),usable=len(ok),medians=med,samples=measurements)
    with (folder/"summary.json").open("x") as f:json.dump(report,f,indent=2,allow_nan=False)
    print(len(measurements),len(ok),med,counts.counts)
if __name__=="__main__":
    if sys.argv[1:]==["--test"]:selftest()
    else:run(Path(sys.argv[1]).resolve(),int(sys.argv[2]))
