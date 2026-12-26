"""Diagnostic independent of reference dimensions, not a box solver.

The frozen estimate supplies only a silhouette and which side faces both eyes.
In each half of a burst, fit a new plane in d space to Q6 samples inside each
visible face. The estimate's normal is not a prior. No gauge file is imported.
Use face_range_score.py to compare the sealed result with development labels.
"""
import argparse
from hashlib import sha256
from pathlib import Path

import dev_roll as d
from dev_roll import cv2, np
from geometry_v11.joint import lines
from geometry_v11.optics import native
from precision_benchmark import samples


def footprint(vertices, cam, axis, side):
    poly = np.int32(np.rint(lines.projection(vertices, cam)[0] * 32))
    bits = [i for i in range(8) if bool(i & (1 << axis)) == side]
    area = np.zeros((480,640),np.uint8)
    cv2.fillConvexPoly(area,cv2.convexHull(poly[bits]),1,shift=5)
    return cv2.erode(area,np.ones((11,11),"u1"),borderValue=0).view(bool)


def fit(rays, disp, cells, cam, basis=None):
    """A cell is one 11x11 footprint. Each cell has one vote, including outliers."""
    order = np.lexsort((disp,cells))
    _, begin, num = np.unique(cells[order],return_index=True,return_counts=True)
    mid = order[begin+num//2]
    if basis is None:
        basis=np.eye(3)
    x,z = rays[mid]@basis.T,disp[mid]
    report = dict(cells=len(mid), pixels=len(cells))
    if len(mid)<8 or np.linalg.matrix_rank(x)!=basis.shape[0]:
        return dict(report,reason="too_few_independent_regions")
    # d = a*x_n + b*y_n + c. Avoid estimating distance from an average Z.
    coef = np.linalg.lstsq(x,z,rcond=None)[0]
    for _ in range(8):
        r = z-x@coef
        sigma = max(1./64., 1.4826*np.median(abs(r-np.median(r))))
        w = np.sqrt(np.minimum(1.,1.345*sigma/np.maximum(1.e-8,abs(r))))
        coef = np.linalg.lstsq(x*w[:,None],z*w,rcond=None)[0]
    gain = cam["fx"]*cam["baseline_mm"]
    norm = np.linalg.norm(coef)
    if not np.isfinite(norm) or norm <= 1.e-8:
        return dict(report,reason="singular_plane")
    n = coef@basis/norm
    error = np.percentile(np.abs(z-x@coef),[50,90])
    points = rays[mid]*gain/z[:,None]
    points[:,0] -= cam["baseline_mm"]*.5
    return dict(report, normal=n, plane_mm=gain/norm-n[0]*cam["baseline_mm"]*.5,
                abs_err_px=error, points=points)


def inspect(ev, cam, mask, part, basis):
    q = ev.med[part]
    disparity = q/64.-cam["d_cx"]
    y,x = np.nonzero(mask & ev.pairs[part] & (q>0) & (q<6144) & (disparity>0.))
    rays = np.c_[(x-cam["cx"])/cam["fx"], (y-cam["cy"])/cam["fy"],np.ones(len(x))]
    cells=(y//11)*640+x//11
    return fit(rays,disparity[y,x],cells,cam),fit(rays,disparity[y,x],cells,cam,basis)


def project(faces):
    """Closest orthonormal basis to the independent plane normals.

    Recompute each support distance after the rotation. Keep the correction
    itself so that a shaky plane cannot silently masquerade as strong evidence.
    No points leave this function.
    """
    stable = []
    for item in faces:
        if "normal" not in item:
            continue
        item["normal"]=np.array(item["normal"])
        if item["abs_err_px"][1] > .5:
            item["reason"]="high_residual"
        else:
            stable.append(item)
    if stable:
        n = np.array([f["normal"] for f in stable])
        u,s,vt = np.linalg.svd(n,full_matrices=False)
        for f, axis in zip(stable,u@vt,strict=True):
            shift = np.rad2deg(np.arccos(np.clip(f["normal"]@axis,-1.,1.)))
            f["orthogonal_correction_deg"]=shift
            f["axis"]=axis
            f["distance_mm"]=np.percentile(f["points"]@axis,[25,50,75])
    for f in faces:
        f.pop("points",None)
    return faces


def observe(frames, cam, shape, support):
    if "corners" not in shape:
        return dict(reason="declined")
    ev = native.Evidence(frames)
    v = np.array(shape["corners"])
    groups = [[],[]]
    standing = [[],[]]
    # Separate diagnostic assuming vertical side faces and a floor-supported
    # carton. Its floor is the frozen sensor estimate and may itself be biased.
    normal=np.array(support["normal"],dtype=float)
    d.require(np.isclose(np.linalg.norm(normal),1.,atol=.0001),"bad support plane")
    basis=np.linalg.svd(normal[None,:])[2][1:]
    for side,axis in np.argwhere(lines.facing(v,cam)):
        mask = footprint(v,cam,axis,side)
        for half,items in enumerate(groups,1):
            free,vertical=inspect(ev,cam,mask,half,basis)
            items.append(dict(free,face=int(axis)))
            if axis:
                standing[half-1].append(dict(vertical,face=int(axis)))
    return dict(halves=[project(g) for g in groups],upright=[project(g) for g in standing],
                elevation_mm=float(support["height_mm"]+.5*cam["baseline_mm"]*normal[0]))


def run(predictions):
    pack=d.read(predictions)
    d.require(pack["type"]=="precision_predictions" and pack["development_only"] and
              not pack["board"] and not pack["blind"] and not pack["accuracy_verified"]
              and len(pack["rows"])==27, "development only")
    d.require(native.connect(),"missing optical kernels")
    rows={}
    for token,frames,cam in samples():
        row=pack["rows"][token]
        rows[token]=observe(frames,cam,row["refine"],row["trace"].get("floor"))
    d.require(rows.keys()==pack["rows"].keys(),"missing cases")
    d.save("face_range",dict(type="face_plane_check",development_only=True, blind=False, board=False,
             accuracy_verified=False, prediction=sha256(d.path(predictions).read_bytes()).hexdigest(),
             code=sha256(Path(__file__).read_bytes()).hexdigest(),rows=rows))


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("predictions")
    run(**vars(p.parse_args()))
