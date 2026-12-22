"""Compare two distinct locations on a *visible* surface, in one exposure.

The chip reports a connected component, which may be only part of the
object. Test the measured point against the finite, binocular patch. Never
substitute the box centre, use a ruler value or create a third dimension.
"""
import cv2
import numpy as np
from .. import panels
from udp_contest_v9 import reliable


def inside(poly, uv):
    return float(cv2.pointPolygonTest(np.asarray(poly, 'f'), tuple(map(float, uv)), True))


def compare(cam, hw, face, q, confidence, *, axial=False):
    pts = np.asarray(face["corners"], float)
    if pts.shape != (4,3) or not np.isfinite(pts).all() or pts[:,2].min() <= 0:
        raise ValueError("malformed patch")
    loc = np.array([float(hw[k]) for k in ("x_mm", "y_mm", "z_mm")])
    if not np.isfinite(loc).all() or loc[2] <= 0 or q.shape != confidence.shape:
        raise ValueError("invalid chip observation")
    center = pts.mean(0)
    if not np.allclose(center, face["xyz"], atol=.01):
        raise ValueError("mismatched face and centre")
    normal = panels.unit(np.cross(pts[1]-pts[0],pts[3]-pts[0]))
    if abs(normal@center)<1.:
        raise ValueError("degenerate surface")
    uv, gap, front = [], [], []
    for i, eye in enumerate(("left","right")):
        poly = np.asarray(face[eye],float)
        if poly.shape!=(4,2) or not np.allclose(panels.project(pts,cam,i),poly,atol=.05):
            raise ValueError("mismatched stereo reprojection")
        a,b = panels.project(np.stack((loc,center)),cam,i)
        gap.append(inside(poly,a))
        front.append(b.tolist())
        uv.append(a.tolist())
    # Signed distance from the FPGA point to the infinite plane. A small
    # value by itself is not a pass. Also require both finite projections.
    orthogonal = float((loc-center)@normal)
    poly = np.asarray(face["left"],float)
    roi = np.array([hw[k] for k in ("x0","y0","x1","y1")],float)
    if np.any(roi[2:]<roi[:2]) or np.any(roi[:2]<0.) or np.any(roi[2:]>=q.shape[::-1]):
        raise ValueError("invalid connected component")
    a,b = roi[:2]-.5,roi[2:]+.5
    rect = np.array([a,[b[0],a[1]],b,[a[0],b[1]]],"f")
    joint = cv2.intersectConvexConvex(poly.astype("f"),rect)[0]
    iou = float(joint/max(1.,cv2.contourArea(poly.astype("f"))+np.prod(b-a)-joint))
    # Sample a symmetric window around the reprojected chip location. A
    # missing centre value is never filled. Local support is a separate test.
    cx,cy = np.rint(uv[0]).astype(int)
    h,w = q.shape
    if not 0<=cx<w or not 0<=cy<h:
        raise ValueError("chip location outside image")
    y0,y1 = max(0,cy-6),min(h,cy+7)
    x0,x1 = max(0,cx-6),min(w,cx+7)
    sample = q[y0:y1,x0:x1]
    flags = confidence[y0:y1,x0:x1]
    ok = reliable(sample,flags)
    if axial:
        ok &= (flags&1)!=0
    y,x = np.nonzero(ok)
    median = None
    if len(x):
        rays = panels.rays(np.column_stack((x+x0,y+y0)),cam)
        pred = cam["d_cx"]+(cam["fx"]*cam["baseline_mm"])*(rays@normal)/(normal@center)
        median = float(np.median(abs(sample[y,x]/64.-pred)))
    direct_code = int(q[cy,cx]) if ok[cy-y0,cx-x0] else None
    plane_residual = abs(orthogonal)*cam["fx"]*cam["baseline_mm"]/(abs(normal@center)*loc[2])
    return dict(chip_uv=uv,face_uv=front,binocular_margin_px=gap,inside_both=min(gap)>=0.,
                iou=iou,signed_to_plane_mm=orthogonal,delta_xyz_mm=(center-loc).tolist(),
                equivalent_error_px=float(plane_residual),local_count=len(x),
                local_median_px=median,direct_q6=direct_code,axial=bool(axial))
