"""Experimental passive stereo panel solution. No station policy or file access.

Only pixel values, disparity, matching flags, calibration and (optionally)
an observed supporting plane enter. A candidate and its evidence are separate.
No reported box may be synthesized from its bounding rectangle alone.
"""
import numpy as np
import cv2
from tangent_cuboid_v9 import initialize
from panel_pose_v9 import fit
from facet_tilt_v9 import refine
from face_witness_v9 import parallax,oriented_roof
from crease_support_v9 import check_seams
from contest_precision_v9 import budget,FACTOR
from metrology_v9 import support_after_update
from udp_contest_v9 import reliable


def estimate(left,right,q6,c,cam,observed=None):
    """Return an offline hypothesis. 'supported' is never a field qualification."""
    images=left,right
    if (not all(a.ndim==2 and a.shape==q6.shape for a in (left,right,c)) or
            q6.dtype!="<u2" or any(a.dtype!="u1" for a in (left,right,c))):
        raise ValueError("bad_panel_input")
    q6=np.where(reliable(q6,c),q6,65535).astype("<u2")
    y=dict(supported=False)
    try:
        seed,scene,meta=initialize(images,q6,c,cam,observed)
        desk=meta["support"]
        dy=desk["shift_y_px"]
        sd=meta["noise"]
        y["desk"]=desk
        q,proof=fit(images,seed,scene,dy)
        q,new,info=refine(images,q,scene,desk,proof)
        y.update(q=q.tolist(),normal=new[0].tolist(),distance_mm=float(new[1]),fit=info)
        y["observed"]=support_after_update(q,*new,q6,6,c,sd)
        checks=[check_seams(im,q,new,e,info["blur"],dy) for e,im in enumerate(images)]
        y["parallax"]=parallax(q,new,dy,checks)
        roof=oriented_roof(q6,c,q,new,sd)
        y["roof"]=roof
        z=roof["median_mm"]
        uncertainty=100*desk["sigma_px"]*z/(cam["fx"]*cam["baseline_mm"])
        stress=FACTOR*np.hypot(info["conditional_sigma_pct"],np.array([1,1,1,3])*uncertainty)
        if not np.isfinite(stress).all() or stress.shape!=(4,):raise ValueError("invalid_sensitivity")
        y["stress"]=stress.tolist()
        if max(stress)>=budget(z) or not np.isfinite(proof["gains"]).all() or min(proof["gains"])<=0:
            raise ValueError("sensitive_to_edges")
        y["supported"]=True
    except (np.linalg.LinAlgError,cv2.error,ValueError,FloatingPointError) as e:
        y["reject"]=str(e) or type(e).__name__
    return y
