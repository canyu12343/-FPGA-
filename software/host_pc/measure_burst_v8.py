"""Offline analysis of a real OSV8 burst. No resize, guessed calibration or demo fallback."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys

for var in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS"):
    os.environ[var]="1"
from calibrate_v8 import read_burst, SIZE, cv2, np
from temporal_v7 import static_pair, measurement_gate
from metrology_v8 import measure_box_v8
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"verification/sim_python"))
from stereo_v6_golden import run_stereo_v6


def rectify(raw,cal):
    if not cal.get("valid") or tuple(cal["size"])!=SIZE:
        raise ValueError("require accepted VGA calibration")
    P1,P2=[np.asarray(cal[k],float) for k in ("P1","P2")]
    b=-P2[0,3]/P2[0,0]
    if not 28<b<33 or abs(b-cal["baseline_mm"])>.01:
        raise ValueError("check baseline or eye order")
    images,masks=[],[]
    for eye in (1,2):
        K,D,R,P=[np.asarray(cal[k+str(eye)],float) for k in ("K","D","R","P")]
        mx,my=cv2.initUndistortRectifyMap(K,D,R,P,SIZE,cv2.CV_32FC1)
        masks.append((mx>=0)&(my>=0)&(mx<=SIZE[0]-1)&(my<=SIZE[1]-1))
        images.append([cv2.remap(f[eye-1],mx,my,cv2.INTER_LINEAR) for f in raw])
    return np.stack(images,axis=1),masks,dict(fx=P1[0,0],fy=P1[1,1],cx=P1[0,2],cy=P1[1,2],
                                              d_cx=P1[0,2]-P2[0,2],baseline_mm=b)


def cloud(path,q,l,cal):
    disp=q.astype(float)/64-cal["d_cx"]
    z=cal["fx"]*cal["baseline_mm"]/np.maximum(disp,.01)
    valid=(q>0)&(q!=65535)&(z>120)&(z<4500)
    y,x=np.nonzero(valid)
    points=np.empty(len(x),dtype=[('x','<f4'),('y','<f4'),('z','<f4'),('v','u1')])
    points['z']=z[valid]
    points['x']=(x-cal["cx"])*points['z']/cal["fx"]
    points['y']=(y-cal["cy"])*points['z']/cal["fy"]
    points['v']=l[valid]
    header=("ply\nformat binary_little_endian 1.0\ncomment units millimeters\n"
            f"element vertex {len(x)}\nproperty float x\nproperty float y\nproperty float z\n"
            "property uchar intensity\nend_header\n")
    with path.open("xb") as f:
        f.write(header.encode("ascii"))
        points.tofile(f)
    return len(x)


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("pair",type=Path)
    ap.add_argument("calib",type=Path)
    ap.add_argument("out",type=Path)
    a=ap.parse_args()
    cal=json.loads(a.calib.read_text(encoding="utf8"))
    imgs,masks,cam=rectify(read_burst(a.pair),cal)
    if len(imgs)!=8:
        raise ValueError("need 8 pairs for motion veto")
    (l,r),motion=static_pair(imgs)
    cv2.setNumThreads(1)
    st=run_stereo_v6(l,r,ok_l=masks[0],ok_r=masks[1],strict_mask=True,
                     strict_c63=True,dmax=96,frac=6,use_zncc=True)
    q=st["ref_q"]
    box=measurement_gate(measure_box_v8(l,r,q,**cam,conf_u8=st["ref_conf"]),l.shape)
    a.out.mkdir(parents=True,exist_ok=False)
    np.save(a.out/"cpu_q6.npy",q)
    count=cloud(a.out/"cpu_cloud_mm.ply",q,l,cam)
    result=dict(source="CPU reference from OSV8 raw VGA",vertices=count,measurement=box,
                frame_ids=json.loads((a.pair/"frames.json").read_text()),
                calib_sha256=hashlib.sha256(a.calib.read_bytes()).hexdigest(),motion=motion)
    text=json.dumps(result,allow_nan=False,indent=2,default=lambda x:x.item())
    print(text)
    (a.out/"measurement.json").write_text(text,encoding="utf8")
    return int(not box["valid"])


if __name__=="__main__":
    raise SystemExit(main())

