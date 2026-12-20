"""Refine one observed box against a locally registered desk. Never warp or replace its raw Q6 samples."""
from edge_bundle_v9 import geometry
from desk_registration_v9 import register,transport
from metrology_v9 import support_after_update
from rigid_kernels_v9 import project_jacobian
import outline_statistics_v9 as optics
import numpy as np


def diagnostic(left,right,q6,confidence,cam,m):
    if not m.get("valid"):raise ValueError("no_initial_geometry")
    q,scene=geometry(m,cam)
    fit=m["fit"]
    images=(left,right)
    noise=float(m["desk_noise_px"])
    refined,evidence=register(images,q6,confidence,scene,q,noise)
    start=transport(q,scene,refined)
    n,b,basis,c=refined
    # The right sensor is sampled at its *actual integer centres*.
    # Removing the measured constant vertical offset from the ray coordinates
    # is equivalent to shifting cy in the right camera. Intensities are never interpolated here.
    def prepare(im,uv,eye):
        offset=np.r_[0.,eye*evidence["shift_y_px"]]
        p=optics.prepare(im,uv+offset)
        p["points"]=p["points"].astype(float)-offset
        return p
    old=fit.get("statistics",{})
    al=fit.get("alignment",{})
    locked=al["sigma_mm"] if al.get("used") else None
    anchor=(al["height"],max(.025,al["sigma_mm"])) if old.get("soft") else None
    report=dict(normal=n.tolist(),distance_mm=float(b),transport=start.tolist(),desk=evidence)
    try:
        q1,res=optics.refine(images,start,n,b,basis,c,locked,anchor,keep_height=bool(old.get("ambiguous")),
                             patch_model=prepare,numeric="analytic")
        uvr=project_jacobian(q1,*refined,1)[0]+[0.,evidence["shift_y_px"]]
        if np.any(uvr<2) or np.any(uvr>np.array(q6.shape[::-1])-3):raise ValueError("clipped_result")
        support=support_after_update(q1,n,b,basis,c,q6,6,confidence,noise)
        report.update(q=q1.tolist(),optical=res,observed=support)
    except (ValueError,np.linalg.LinAlgError) as e:
        report["error"]=str(e)
    return report
