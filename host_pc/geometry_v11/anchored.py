"""Low-latency Q6 verification of the *current* FPGA candidate.

The detector can reject a proposal, but cannot create one on an old frame.
An independently scanned host scene may find a surface in another path.
"""
import cv2
import numpy as np
from udp_contest_v9 import reliable
from . import panels as p, visible


def seed(data,cam,rect):
    q,c=data[2:]
    x,y,X,Y=[int(rect[k]) for k in ("x0","y0","x1","y1")]
    p.need(0<=x<X<q.shape[1] and 0<=y<Y<q.shape[0] and rect["z_mm"]>0,"invalid_roi")
    # Evaluate the proposal before collecting support outside the rectangle.
    step=max(1,int(np.sqrt((X-x+1)*(Y-y+1)/2600)))
    iy,ix=np.mgrid[y:Y+1:step,x:X+1:step]
    d=q[iy,ix].astype(float)/64.
    fb=cam["fx"]*cam["baseline_mm"]
    ref=fb/rect["z_mm"]
    use=reliable(q[iy,ix],c[iy,ix])&(abs(d-ref)<max(2.,.13*ref))
    p.need(use.sum()>=48 and use.mean()>.24,"weak_anchor")
    n,o,sig=p.pencil(np.column_stack((ix[use],iy[use],d[use])),cam)
    p.need(sig<.60,"multiple_depths")
    # Search a margin of two ZNCC footprints. Keep only the connected
    # planar support containing the largest overlap with the hardware ROI.
    iy,ix=np.mgrid[max(0,y-22):min(q.shape[0],Y+23):step,max(0,x-22):min(q.shape[1],X+23):step]
    d=q[iy,ix].astype(float)/64.
    uv=np.column_stack((ix.ravel(),iy.ravel()))
    pred=fb*(p.rays(uv,cam)@n)/o+cam["d_cx"]
    use=reliable(q[iy,ix],c[iy,ix])&(abs(d-pred.reshape(d.shape))<max(.45,3*sig))
    inside=use&(ix>=x)&(ix<=X)&(iy>=y)&(iy<=Y)
    m,lab=cv2.connectedComponents(cv2.dilate(use.astype("u1"),np.ones((3,3),"u1")))
    count=np.bincount(lab[inside],minlength=m)
    p.need(m>1 and max(count[1:])>=48,"fragmented_surface")
    use&=lab==(1+count[1:].argmax())
    samples=np.column_stack((ix[use],iy[use],d[use]))
    n,o,sig=p.pencil(samples,cam)
    p.need(sig<.50 and min(np.ptp(samples[:,:2],axis=0))>=16,"small_or_unstable")
    rays=p.rays(samples[:,:2],cam)
    p.need(min(rays@n)>.08,"silhouette")
    points=rays*(o/(rays@n))[:,None]
    basis=p.basis(points,n)
    lo,hi=np.percentile(points@basis,[1.,99.],axis=0)
    scale=np.median(points[:,2])/cam["fx"]
    return dict(B=basis,n=n,offset=o,scale=scale,lo=lo,hi=hi,xyz=points,base=samples,sigma=sig)


def localize(data,cam,proposal,diagnostic=False):
    try:
        p.need(proposal is not None,"no_proposal")
        candidate=p.candidate(seed(data,cam,proposal),data,cam)
        iou=visible.correspondence(candidate["roi"],proposal)
        p.need(iou>=.50,"wrong_component")
        evidence=visible.accept(candidate,cam,*data[2:])
        surf=dict(found=True,method="FPGA_front",roi=candidate["roi"].tolist(),uv=candidate["uv"].tolist(),
                  xyz=candidate["xyz"].tolist(),range_mm=float(np.linalg.norm(candidate["xyz"])))
        out=dict(surface=surf,plane=dict(
            left=candidate["l"].tolist(),right=candidate["r"].tolist(),corners=candidate["corners"].tolist(),
            xyz=candidate["corners"].mean(0).tolist(),normal=candidate["n"].tolist(),
            observed=candidate["dims"].tolist(),n=candidate["npts"],coverage=candidate["coverage"],
            inlier_fraction=candidate["density"],sigma_px=candidate["sig"],exterior=evidence,
            proposal_iou=iou,thickness_observed=False),
            reason="verified_proposal",box=None)
        if diagnostic:
            from .hull import solve
            out["side_tests"]=solve(candidate,cam,data[:2])
        return out
    except (p.Rejected,np.linalg.LinAlgError) as e:
        return dict(surface=dict(found=False,reason=str(e)),reason=str(e),box=None)
