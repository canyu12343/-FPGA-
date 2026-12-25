"""Development. Hold one registered desk fixed, fit the shared height with an independent roof observation."""
import numpy as np
import cv2
from edge_bundle_v9 import geometry
import outline_statistics_v9 as optics
from metrology_v9 import support_after_update
from roof_pair_v9 import estimate


def trial(left,right,q6,confidence,cam,m,stage):
    if not m.get("valid") or "normal" not in stage:raise ValueError("no_support")
    images=left,right
    q=np.asarray(stage["transport"])
    desk=stage["desk"]
    noise=m["desk_noise_px"]
    _,scene=geometry(dict(m,plane_n=stage["normal"],plane_d=stage["distance_mm"]),cam)
    n,b,basis,c=scene
    blur=m["fit"].get("statistics",{}).get("sigma",.85)
    roof=estimate(images,q6,confidence,q,scene,noise,desk,blur)
    output=dict(roof=roof)
    scans=[]
    def prepare(im,uv,e):
        offset=np.r_[0.,e*desk["shift_y_px"]]
        r=optics.prepare(im,uv+offset)
        r["points"]=r["points"].astype(float)-offset
        r["numeric"]="analytic"
        scans.append(r)
        return r
    try:
        anchor=roof["height_mm"],roof["sigma_mm"]
        fit,opt=optics.refine(images,q,*scene,soft=anchor,patch_model=prepare,numeric="analytic")
        effective=np.hypot(anchor[1],.5*(fit[5]-anchor[0]))
        joined=optics.sensitivity(scans,fit,*scene,opt["sigma"],effective)
        for e,im in enumerate(images):
            uv=optics.project(fit,*scene,e)+[0.,e*desk["shift_y_px"]]
            if np.any(uv<3.) or np.any(uv>np.array(im.shape[::-1])-4):raise ValueError("clipped")
        support=support_after_update(fit,*scene,q6,6,confidence,noise)
        output.update(q=fit.tolist(),optical=opt,observed=support,conditional_sigma_pct=joined)
    except (np.linalg.LinAlgError,ValueError,cv2.error) as exc:output["error"]=str(exc)
    return output
