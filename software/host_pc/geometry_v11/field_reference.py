"""Check whether a stationary raw stereo scene still matches a declared empty floor.

No warp is applied to camera pixels or native disparity. An unconfirmed
reference cannot contribute geometry. There are no labels, prompts, filenames
or expected object dimensions in this module.
"""
import cv2
import numpy as np
from . import field_support as support,burst
from .panels import need


def raw_mean(frames):
    need(len(frames)==8,"eight_native_frames_required")
    return [np.rint(np.mean([f[k] for f in frames],0,dtype=np.float32)).astype("u1")
            for k in ("raw_left","raw_right")]


def features(image):
    kp,d=cv2.SIFT_create(nfeatures=1100,contrastThreshold=.018).detectAndCompute(image,None)
    return np.array([k.pt for k in kp],dtype=np.float64).reshape(-1,2),d,image.shape


def match(first,second):
    """Only measured residuals with broad spatial support certify an unmoved view."""
    x,u,shape=first
    y,v,other=second
    if shape!=other or min(len(x),len(y))<16:return dict(ok=False,reason="few_features")
    engine=cv2.BFMatcher()
    def directed(a,b):
        return {(m.queryIdx,m.trainIdx) for m,n in engine.knnMatch(a,b,k=2) if m.distance<.75*n.distance}
    pairs=sorted(directed(u,v)&{(j,i) for i,j in directed(v,u)})
    if len(pairs)<16:return dict(ok=False,reason="few_mutual_matches")
    i,j=np.asarray(pairs).T
    pts,dst=x[i],y[j]
    model,mask=cv2.estimateAffinePartial2D(pts,dst,method=cv2.RANSAC,ransacReprojThreshold=1.5)
    if model is None:return dict(ok=False,reason="no_common_background")
    inliers=mask.ravel()>0
    if inliers.sum()<16:return dict(ok=False,reason="no_common_background")
    pts=pts[inliers]
    shift=dst[inliers]-pts
    median,high=np.percentile(np.linalg.norm(shift,axis=1),[50,90])
    ntiles=len(np.unique(np.floor(pts*4./shape[::-1]),axis=0))
    span=np.ptp(pts,0)/shape[::-1]
    spread=ntiles>=5 and np.min(span)>.4
    unchanged=bool(spread and median<.5 and high<1.25)
    return dict(ok=unchanged,reason="ok" if unchanged else ("motion" if spread else "local_only"),
                inliers=int(len(pts)),tiles=int(ntiles),span=span.tolist(),shift_px=np.median(shift,0).tolist(),
                median_px=float(median),p90_px=float(high))


def registration(first,second):
    eyes=[match(a,b) for a,b in zip(first,second,strict=True)]
    need(len(eyes)==2,"both_eyes_required")
    return dict(ok=all(e["ok"] for e in eyes),eyes=eyes)


def describe(frames):
    return [features(a) for a in raw_mean(frames)]


def corroborate(frames,cam,ref):
    """Independently confirm the transferred floor on both halves of the current Q6 burst."""
    need(len(frames)==8,"eight_native_frames_required")
    (n,b,_,_),_,summary=ref
    plane=-n*cam["fx"]*cam["baseline_mm"]/b
    q=np.stack([f["disp_q"] for f in frames])
    c=np.stack([f["conf"] for f in frames])
    h,w=q.shape[1:]
    proof=[]
    for seg in (slice(0,4),slice(4,8)):
        rays,d,x,y,_=support.pool(q[seg],c[seg],cam)
        tol=np.maximum(.125,np.minimum(.5,3*summary["sigma_px"]))
        residual=d-rays@plane
        hit=(abs(residual)<=tol)&(y>=h*.45)
        need(hit.sum()>=36,"too_few_floor_cells")
        tiles=np.histogram(x[hit],6,(0,w))[0]
        need((tiles>=4).sum()>=4 and np.ptp(x[hit])>.45*w and np.ptp(y[hit])>.15*h,
             "insufficient_floor_extent")
        bias=float(np.median(residual[hit]))
        need(abs(bias)<tol*.5,"new_floor_bias")
        proof.append(dict(confirmed=int(hit.sum()),offset_px=bias,tiles=tiles.tolist()))
    return proof


class Reference:
    def __init__(self,frames,cam):
        self.cam=dict(cam)
        self.features=describe(frames)
        self.floor=support.estimate(frames,cam)

    def check(self,frames,cam):
        need(self.cam==cam,"other_camera")
        proof=registration(self.features,describe(frames))
        need(proof["ok"],"background_moved_or_unproven")
        need(burst.check([(f["raw_left"].copy(),f["raw_right"].copy()) for f in frames])<=1.,
             "moved_surface")
        proof["halves"]=corroborate(frames,cam,self.floor)
        return self.floor,proof
