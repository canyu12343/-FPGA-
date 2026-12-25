"""Only the two images in the sealed Parcel3D TRAIN archive reach the estimator.

The second exposure is an engineering perturbation of the same scene, not
an independent example or a measurement of sensor noise.
"""
from train_io import ROOT,SIM,OUT,Path,np,cv2,sha,get,require,store,stamp,sys
from train_proposals import roster,PACK,DESIGN,INPUTS
from placement_matrix import rgb_luma
import hashlib,re

def fingerprint(*arrays):
    d=hashlib.sha256()
    for a in arrays:d.update(a.tobytes())
    return d.hexdigest()

def folder(key):
    require(re.fullmatch(r"spatial_\d{8}_\d{6}_\d{6}",key),"folder")
    d=SIM/key
    require(d.resolve()==d,"unexpected location")
    return d

def cameras(scale):
    for rec in roster():
        p=PACK/rec["file"]
        require(p.parent==PACK and sha(p)==rec["sha256"],"unverified input")
        with np.load(p,allow_pickle=False) as a:
            L,R=a["left"],a["right"]
        if L.shape[0]!=scale:continue
        require(L.dtype==R.dtype==np.uint8 and L.shape==R.shape and
                L.shape in ((480,640),(720,1280)),"format")
        yield p.name,rec["sha256"],np.ascontiguousarray(L),np.ascontiguousarray(R)

def transform(l,r,mode,j):
    if mode=="clean":return l,r
    require(mode in ("dim","mixed"),"unknown exposure")
    # Distinct deterministic disturbances. No labels, masks or ranges here.
    rng=np.random.default_rng(3223+j*179+(90 if mode=="mixed" else 0))
    yy,xx=np.indices(l.shape,dtype="f")
    if mode=="mixed":
        # Small residual shear after rectification.
        yy+=.25*np.sin(.031*xx)+.10*(yy/l.shape[0]-.5)
        r=cv2.remap(r,xx,yy,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REFLECT101)
    out=[]
    for e,image in enumerate((l,r)):
        if mode=="dim":gain,noise=(.27,.32)[e],4.5
        else:gain,noise=(.69,.85)[e],3.5
        signal=image.astype("f")*gain+noise*rng.standard_normal(image.shape,dtype="f")
        out.append(rgb_luma(signal))
    return tuple(out)

def digest():
    return dict(design=DESIGN,inputs=INPUTS,source=sha(Path(__file__)),
             sensor=sha(ROOT/"verification/v9_verify/placement_matrix.py"),roster=sha(ROOT/"verification/v9_verify/train_proposals.py"))

def decode(src,entry,kind):
    p=src/entry["outputs"][kind]["name"]
    require(p.parent==src and p.resolve()==p and sha(p)==entry["outputs"][kind]["sha"],"prediction")
    h,w=entry["shape"]
    raw=p.read_bytes()
    require(len(raw)==3*h*w,"planes")
    return np.frombuffer(raw,"<u2",h*w).reshape(h,w),np.frombuffer(raw,"u1",offset=2*h*w).reshape(h,w)

