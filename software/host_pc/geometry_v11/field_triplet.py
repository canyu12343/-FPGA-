"""Development-only geometric consistency check for texture-poor parcels.

For a horizontal image segment, its ground intersections determine its
direction independently of plane height. A foot, front fold and rear rim
then give the six parameters of a cuboid. Missing contact, duplicate
crossings or inconsistent native support leave the group unresolved.
These are diagnostic candidates, not verified live dimensions.
"""
from itertools import product
import numpy as np
import cv2
from udp_contest_v9 import reliable
from . import panels as p, measure, field_rim, field_support
from .panels import need


def rays(pixel,cam,eye):
    return p.rays(pixel+[eye*cam["d_cx"],0.],cam)


def observed(im):
    v=cv2.createLineSegmentDetector(cv2.LSD_REFINE_STD).detect(im)[0]
    if v is None:return np.empty((0,2,2))
    return v.reshape(-1,2,2)


def segments(lines,n,h,cam,eye,shape):
    size=np.array(shape[::-1])
    dx=lines[:,1]-lines[:,0]
    valid=(abs(dx[:,0])>=max(25.,size[0]*.045))&(abs(dx[:,0])>abs(dx[:,1]))
    seg=lines[valid].astype(float)
    flip=dx[valid,0]<0
    seg[flip]=seg[flip,::-1]
    r=rays(seg.reshape(-1,2),cam,eye).reshape(-1,2,3)
    lam=-(r@n)
    origin=np.array([cam["baseline_mm"]*eye,0.,0.])
    # The plane h + n·X = 0 is expressed in left-camera coordinates.
    # A rolling rig gives the right centre a different signed height.
    ground=r*((h+origin@n)/np.maximum(lam,.01))[:,:,None]+origin
    d=ground[:,1]-ground[:,0]
    u=d/np.maximum(np.linalg.norm(d,axis=1),1.e-7)[:,None]
    w=np.cross(n,u)
    dist=np.sum(ground[:,0]*w,axis=1)
    centers=seg.mean(1)
    score=(seg[:,1,0]-seg[:,0,0])/(1.+3.*np.sum(((centers-[cam["cx"],cam["cy"]])/size)**2,axis=1))
    keep=(np.min(lam,axis=1)>.035)&(w[:,2]>.25)&(dist>0.)&(seg.min((1,2))>2.)
    keep&=np.all(seg<size-2,axis=(1,2))
    order=np.flatnonzero(keep)[np.argsort(-score[keep])[:70]]
    return [(seg[i],r[i],u[i],w[i],ground[i],dist[i]) for i in order]


def from_segments(seg,n,h,cam,eye):
    lens=np.array([cam["baseline_mm"]*eye,0.,0.])
    for pixel,_,u,v,bottom,D in seg:
        a=np.linalg.norm(bottom[1]-bottom[0])
        X=bottom[0]
        tick=(bottom-lens)[:,2].mean()/cam["fx"]
        for top,rr,uu,_,_,_ in seg:
            if uu@u<.993 or top[:,1].mean()>pixel[:,1].mean()-18.:continue
            if np.min(rr@v)<=.05:continue
            y=rr*((D-lens@v)/(rr@v))[:,None]+lens
            hh=h+y@n
            H=hh.mean()
            near=(y-X)@u
            if not 15*tick<H<h-10*tick or np.ptp(hh)>5*tick:continue
            # All three edges must span approximately the same two uprights.
            if max(abs(near-[0,a]))>max(.07*a,4*tick):continue
            for rear,back,ur,_,_,_ in seg:
                if ur@u<.991 or rear[:,1].mean()>top[:,1].mean()-4.:continue
                far=back*((H-h-lens@n)/(back@n))[:,None]+lens
                b=(far-X)@u
                z=(far-X)@v
                depth=z.mean()
                if max(abs(b-[0,a]))>max(.07*a,4*tick):continue
                if not 6*tick<depth or np.ptp(z)>max(12*tick,.16*depth):continue
                left,right=np.median([[0.,a],near,b],axis=0)
                O=X+u*left
                axes=np.array([H*n,(right-left)*u,depth*v])
                yield O+np.column_stack([(np.arange(8)&k)>0 for k in (1,2,4)])@axes


def witness(xyz,frames,cam,n):
    """Corroborate a predicted top and front on native Q6 from two time halves."""
    need(len(frames)==8,"eight_native_frames_required")
    out=[]
    S=np.array(xyz)
    for ids,normal in (([1,3,7,5],n),([0,1,3,2],p.unit(S[4]-S[0]))):
        pts=S[ids]
        uv=p.project(pts,cam)
        mask=cv2.fillConvexPoly(np.zeros(frames[0]["disp_q"].shape,"u1"),np.rint(uv).astype("i"),1)
        y,x=np.nonzero(cv2.erode(mask,np.ones((9,9),"u1"),borderValue=0))
        need(len(x)>65,"insufficient_patch")
        ray=p.rays(np.stack([x,y],axis=1),cam)
        dist=pts[0]@normal
        need(abs(dist)>1.,"unobservable_plane")
        pred=cam["fx"]*cam["baseline_mm"]*(ray@normal)/dist
        need(np.min(pred)>0.,"backfacing")
        q=np.stack([f["disp_q"][y,x] for f in frames])
        c=np.stack([f["conf"][y,x] for f in frames])
        residual=q.astype(float)/64.-cam["d_cx"]-pred[None]
        valid=reliable(q,c)&((c&192)==192)
        parts=[]
        for sub in (slice(4),slice(4,None)):
            eligible=valid[sub].sum(0)>=2
            hit=(valid[sub]&(abs(residual[sub])<=.9)).sum(0)>=2
            cells=np.unique((y[hit]//11)*mask.shape[1]+x[hit]//11)
            need(hit.sum()>=32 and len(cells)>=4,"sparse_depth_support")
            parts.append(dict(native=int(eligible.sum()),matches=int(hit.sum()),cells=int(len(cells)),
                 fraction=float(hit.sum()/max(1,eligible.sum()))))
        out.append(parts)
    need(min(a["fraction"] for a in out[0])>.5,"weak_lid")
    return dict(lid=out[0],wall=out[1])


def hypotheses(images,n,h,cam):
    views=[]
    for eye,im in enumerate(images):
        source=segments(observed(im),n,h,cam,eye,im.shape)
        poses=list(from_segments(source,n,h,cam,eye))
        need(0<len(poses)<=64,"no_unique_set_of_edges")
        views.append(poses)
    for first,second in product(*views):
        gap=max(float(np.max(np.linalg.norm(p.project(first,cam,e)-p.project(second,cam,e),axis=1)))
                for e in range(2))
        if gap>4.:continue
        shared=(first+second)*.5
        u=p.unit(shared[2]-shared[0])
        v=p.unit(np.cross(n,u))
        spans=np.linalg.norm(shared[[1,2,4]]-shared[0],axis=1)
        length=np.column_stack([(np.arange(8)&k)>0 for k in (1,2,4)])*spans
        pts=shared.mean(0)+(length-spans*.5)@np.array([n,u,v])
        try:box=measure.geometry(spans[[1,2,0]],pts,cam,sensor=images[0].shape[::-1])
        except measure.NUMERIC:continue
        yield box,gap


def inspect(frames,cam):
    (n,h,_,_),_,_=field_support.estimate(frames,cam)
    images=field_rim.data8(frames)[:2]
    results=[]
    for box,gap in hypotheses(images,n,h,cam):
        try:check=witness(box["corners"],frames,cam,n)
        except measure.NUMERIC:continue
        results.append(dict(candidate=box,max_pair_gap_px=gap,observations=check,
                     diagnostic_only=True,accuracy_verified=False))
    need(len(results)==1,"not_one_supported_hypothesis")
    return results[0]
