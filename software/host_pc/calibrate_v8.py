"""VGA-only offline calibration. Fit and validation must use different poses."""
import argparse
import hashlib
import json
from pathlib import Path
import sys, site
import numpy as np
sys.path.append(site.getusersitepackages())
import cv2

SIZE = (640,480)


def read_burst(folder):
    receipt=json.loads((folder/"link.json").read_text(encoding="utf8"))
    if receipt.get("mode")!=1 or receipt.get("accepted") is not True:
        raise ValueError("capture did not pass live link gate")
    ids=json.loads((folder/"frames.json").read_text())
    if len(ids) not in (1,8) or any(not isinstance(i,int) or not 0<=i<2**32 for i in ids):
        raise ValueError("invalid frame ids")
    if any((b-a)%2**32!=1 for a,b in zip(ids,ids[1:])):
        raise ValueError("non-consecutive burst")
    imgs=[]
    for fid in ids:
        pair=[]
        for eye in "LR":
            img=cv2.imread(str(folder/f"{fid}_{eye}.png"),cv2.IMREAD_UNCHANGED)
            if img is None or img.dtype!=np.uint8 or img.shape!=SIZE[::-1]:
                raise ValueError("need original VGA grayscale, not resized thumbnails")
            pair.append(img)
        imgs.append(pair)
    return np.asarray(imgs)


def fit(views,grid,square):
    model=np.zeros((np.prod(grid),3),np.float32)
    model[:,:2]=np.mgrid[:grid[0],:grid[1]].T.reshape(-1,2)*square
    train=[v for i,v in enumerate(views) if i%5!=4]
    check=views[4::5]
    if len(train)<16 or len(check)<4:
        raise ValueError("need >=20 usable poses including >=4 for validation")
    obj=[model]*len(train)
    left,right=map(list,zip(*train))
    _,k1,d1,_,_=cv2.calibrateCamera(obj,left,SIZE,None,None)
    _,k2,d2,_,_=cv2.calibrateCamera(obj,right,SIZE,None,None)
    rms,k1,d1,k2,d2,R,T,_,_=cv2.stereoCalibrate(obj,left,right,k1,d1,k2,d2,SIZE,
                                                flags=cv2.CALIB_FIX_INTRINSIC)
    r1,r2,p1,p2,Q,_,_=cv2.stereoRectify(k1,d1,k2,d2,SIZE,R,T,flags=cv2.CALIB_ZERO_DISPARITY,alpha=0)
    errors=[]
    for a,b in check:
        l=cv2.undistortPoints(a,k1,d1,R=r1,P=p1)
        r=cv2.undistortPoints(b,k2,d2,R=r2,P=p2)
        errors.extend(abs(l[:,0,1]-r[:,0,1]))
    base=float(-p2[0,3]/p2[0,0])
    p95=float(np.percentile(errors,95))
    # Engineering gates, not a guarantee of dimensional accuracy.
    ok=bool(np.isfinite([rms,base,p95]).all() and 28<base<33 and rms<=.5 and p95<=.5 and p1[0,0]>0)
    return dict(valid=ok,size=SIZE,train=len(train),heldout=len(check),square_mm=square,
                rms=float(rms),p95_vertical_px=p95,baseline_mm=base,
                **{key:val.tolist() for key,val in zip("K1 D1 K2 D2 R T R1 R2 P1 P2 Q".split(),
                                                         (k1,d1,k2,d2,R,T,r1,r2,p1,p2,Q))})


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument("parent", type=Path)
    ap.add_argument("--square-mm",type=float,required=True)
    ap.add_argument("--cols",type=int,default=9)
    ap.add_argument("--rows",type=int,default=6)
    ap.add_argument("--out",type=Path,required=True)
    args=ap.parse_args()
    if args.square_mm<=0:ap.error("square must be measured in mm")
    grid=(args.cols,args.rows)
    views,origin=[],[]
    for manifest in sorted(args.parent.rglob("frames.json")):
        try:
            l,r=read_burst(manifest.parent)[0]
        except (ValueError,OSError) as exc:
            print("Skipping rejected capture",manifest,exc)
            continue
        a,b=[cv2.findChessboardCornersSB(img,grid,flags=cv2.CALIB_CB_EXHAUSTIVE|cv2.CALIB_CB_ACCURACY)[1]
             for img in (l,r)]
        if a is None or b is None:continue
        if np.linalg.norm(a-b[::-1])<np.linalg.norm(a-b):b=b[::-1].copy()
        if any(np.mean(np.linalg.norm(prev-a,axis=2))<5 for prev,_ in views):continue
        views.append((a,b))
        origin.append(dict(path=str(manifest.parent),sha256=hashlib.sha256(l.tobytes()+r.tobytes()).hexdigest()))
    result=fit(views,grid,args.square_mm)
    result["poses"]=origin
    with args.out.open("x",encoding="utf8") as f:
        json.dump(result,f,indent=2,allow_nan=False)
    print({k:result[k] for k in ("valid","train","heldout","rms","p95_vertical_px","baseline_mm")})
    return int(not result["valid"])


if __name__=="__main__":
    raise SystemExit(main())

