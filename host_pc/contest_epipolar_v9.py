"""Observed vertical disparities of the 9 by 6 INTERNAL corners sent in a single OSC9 frame.
No image remapping, homography alignment, vertical shift subtraction, point deletion or fitting here.
"""
from workstation_depth_v9 import cv2,np

SHAPE=(9,6)
KEYS=("raw_left","raw_right","left","right")


def corner_grid(gray):
    if gray.ndim!=2 or gray.dtype!=np.uint8:raise ValueError("bad_raster")
    flags=cv2.CALIB_CB_NORMALIZE_IMAGE|cv2.CALIB_CB_ACCURACY
    found,pts=cv2.findChessboardCornersSB(gray,SHAPE,flags=flags)
    if not found or pts is None or pts.size!=108:raise ValueError("checker_not_found")
    p=pts.reshape(6,9,2).astype("d")
    if not np.isfinite(p).all():raise ValueError("checker_not_finite")
    return p


def axes(p):
    v=np.array([np.diff(p,axis=a).mean((0,1)) for a in (0,1)])
    lengths=np.linalg.norm(v,axis=1)
    if np.min(lengths)<3:raise ValueError("small_checker")
    v/=lengths[:,None]
    if abs(np.linalg.det(v))<.30:raise ValueError("grazing_checker")
    return v


def align(p,reference):
    # A 180-degree indexing ambiguity is resolved from directions alone.
    # The vertical residual being measured is never the ordering criterion.
    similarity=np.sum(axes(p)*reference,axis=1)
    if np.all(similarity>.80):return p
    if np.all(similarity<-.80):return p[::-1,::-1].copy()
    raise ValueError("ambiguous_or_mirrored_grid")


def summary(dy):
    dy=np.asarray(dy,dtype="d").ravel()
    if not dy.size or not np.isfinite(dy).all():raise ValueError("no_corners")
    a=np.abs(dy)
    return dict(count=int(dy.size),bias_px=float(np.mean(dy)),rms_px=float(np.sqrt(np.mean(dy**2))),
                median_abs_px=float(np.median(a)),p95_abs_px=float(np.quantile(a,.95)),
                max_abs_px=float(np.max(a)),over_one_px=int((a>1).sum()))


def compare(frame):
    result=dict(kind="epipolar",frame_id=frame["frame_id"],calib_id=frame["calib_id"],
                crc32=frame["crc32"],tick=frame["certificate"]["tick"],checker=[9,6],eligible=False)
    points={}
    for k in KEYS:
        try:
            pts=corner_grid(frame[k])
            if not points:reference=axes(pts)
            points[k]=align(pts,reference)
        except (cv2.error,ValueError) as exc:
            return dict(result,reason=k+"/"+(str(exc) if isinstance(exc,ValueError) else "checker_error"))
    result["corners"]={k:p.reshape(-1,2).tolist() for k,p in points.items()}
    for prefix,k,l in (("raw","raw_left","raw_right"),("rectified","left","right")):
        dx,dy=(points[k]-points[l]).reshape(-1,2).T
        result[prefix]=dict(summary(dy),median_d_px=float(np.median(dx)),dy_px=dy.tolist())
    if not frame["calib_id"]:result["reason"]="identity_grid"
    elif not 0<result["rectified"]["median_d_px"]<96:result["reason"]="eye_order_or_search_range"
    else:result["eligible"]=True
    return result


def ensemble(rows):
    """All attempts and all points including the tails; no selection by numerical quality."""
    valid=[r for r in rows if r.get("eligible")]
    counts=dict(attempts=len(rows),usable=len(valid),unusable=len(rows)-len(valid))
    if not valid:return counts
    if len({r["calib_id"] for r in valid})!=1 or not all(r["calib_id"] for r in valid):
        raise ValueError("mixed_grid")
    if len({(r["tick"],r["frame_id"]) for r in valid})!=len(valid):
        raise ValueError("duplicated_checker")
    return dict(counts,**{k:summary([r[k]["dy_px"] for r in valid]) for k in ("raw","rectified")})
