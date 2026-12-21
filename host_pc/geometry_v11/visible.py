"""Localize a supported rectangular surface when there is no reliable table.

Report the extent of the observed silhouette projected onto the Q6 plane.
That extent can include part of a narrow adjacent wall. It is deliberately
not a physical box dimension. Never infer a cuboid from the rectangle.
"""
import numpy as np
from . import panels as p
from udp_contest_v9 import reliable


def exterior(face,cam,q,c):
    # Test the displaced disparity on either side of the candidate. A
    # printed rectangle does not end the plane. Stay outside the 11x11
    # refinement footprint for the background probe, in calibrated rays.
    mask=reliable(q,c)
    fb=cam["fx"]*cam["baseline_mm"]
    h,w=q.shape
    edges=[]
    for a,b in zip(face["corners"],np.roll(face["corners"],-1,axis=0)):
        outward=p.unit(np.cross(b-a,face["n"]))
        mid=a+np.linspace(.1,.9,49)[:,None]*(b-a)
        lines=mid[:,None,:]+outward*np.array([-9.,-6.,12.,17.,22.])[:,None]*face["scale"]
        pos=np.rint(p.project(lines,cam)).astype(int)
        x,y=pos.transpose(2,0,1)
        inside=(x>=0)&(x<w)&(y>=0)&(y<h)
        y,x=np.clip(y,0,h-1),np.clip(x,0,w-1)
        expected=fb*(p.rays(pos.reshape(-1,2),cam)@face["n"])/face["offset"]+cam["d_cx"]
        ok=inside&mask[y,x]
        delta=q[y,x].astype(float)/64.-expected.reshape(x.shape)
        limit=max(.6,3.5*face["sig"])
        same=(abs(delta)<=limit)&ok
        behind=(delta<-limit)&ok
        inner=np.mean(same[:,:2].any(axis=1))
        outside=np.mean(same[:,2:].any(axis=1))
        farther=np.mean(behind[:,2:].any(axis=1))
        edges.append(dict(inside=float(inner),continues=float(outside),farther=float(farther)))
    return edges


def correspondence(xy,proposal):
    if not proposal:return None
    a=np.array([proposal["x0"],proposal["y0"]])
    b=np.array([proposal["x1"],proposal["y1"]])+1
    overlap=np.prod(np.maximum(np.minimum(xy[2:],b)-np.maximum(xy[:2],a),0.))
    area=np.prod(xy[2:]-xy[:2])+np.prod(b-a)-overlap
    return float(overlap/area) if area>0 else 0.


def accept(face,cam,q,c):
    p.need(face["supported"],"weak_rims")
    p.need(face["sig"]<.5,"noisy_plane")
    edges=exterior(face,cam,q,c)
    p.need(max(e["continues"] for e in edges)<.5,"same_plane_outside")
    p.need(sum(e["farther"]>=.25 for e in edges)>=2,"unknown_exterior")
    p.need(sum(e["inside"]>=.20 for e in edges)>=3,"isolated_print")
    return edges


def estimate(data,cam,proposal=None,diagnostic=False):
    try:
        rectangles,_,_=p.patches(data,cam,cap=1)
        p.need(bool(rectangles),"no_plane")
        face=p.candidate(rectangles[0],data,cam)
        edges=accept(face,cam,*data[2:])
        roi=face["roi"]
        surface=dict(found=True,method="measured_front",roi=roi.tolist(),
                     uv=face["uv"].tolist(),xyz=face["xyz"].tolist(),
                     range_mm=float(np.linalg.norm(face["xyz"])))
        out=dict(surface=surface,plane=dict(
            left=face["l"].tolist(),right=face["r"].tolist(),corners=face["corners"].tolist(),
            xyz=face["corners"].mean(0).tolist(),normal=face["n"].tolist(),
            observed=face["dims"].tolist(),n=face["npts"],coverage=face["coverage"],
            inlier_fraction=face["density"],sigma_px=face["sig"],exterior=edges,
            proposal_iou=correspondence(roi,proposal),thickness_observed=False),
            reason="single_surface",box=None)
        if diagnostic:
            from . import hull
            out["side_tests"]=hull.solve(face,cam,data[:2])
        return out
    except p.Rejected as error:
        return dict(surface=dict(found=False,reason=str(error)),reason=str(error),box=None)
