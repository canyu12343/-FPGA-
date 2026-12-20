"""Second, independent measurement candidate for objects with observable panel creases.

Both contours are found anew. Previous object dimensions and silhouette poses
are deliberately excluded. Only a currently observed desk may be passed in.
"""
import cv2
import numpy as np
from tangent_cuboid_v9 import base,contours,dimensions
from desk_registration_v9 import register,transport
from distributed_desk_v9 import plane
from panel_pose_v9 import fit
from face_witness_v9 import proof


def support(images,q6,c,q,scene,noise):
    try:
        new,info=plane(images,q6,c,q,scene,noise)
        info["recentered"]=False
    except ValueError as e:
        if str(e)!="unsettled_support":raise
        # Some close-up steep disparity ramps initially progress at only
        # half a step per iteration. Recenter the interpolation stencils once.
        # Exactly the same convergence threshold and validation still apply.
        initial,start=register(images,q6,c,scene,q,noise)
        q1=transport(q,scene,initial)
        new,info=plane(images,q6,c,q1,initial,noise)
        info.update(recentered=True,initial_steps=start["iterations"],
                    overall_tilt_deg=float(np.degrees(np.arccos(np.clip(new[0]@scene[0],-1.,1.)))))
        if info["overall_tilt_deg"]>1.5:raise ValueError("unstable_orientation")
    return new,info


def solve(left,right,q6,c,cam,observed=None):
    images=left,right
    scene,noise=base(q6,c,cam,observed)
    outlines=contours(images,q6,c,scene,noise)
    q,first=dimensions(outlines,scene)
    new,desk=support(images,q6,c,q,scene,noise)
    start,second=dimensions(outlines,new,desk["shift_y_px"])
    candidate,edges=fit(images,start,new,desk["shift_y_px"])
    report=dict(q=candidate.tolist(),normal=new[0].tolist(),distance=float(new[1]),plane=desk,
                noise=noise,initial=first,registered=second,fit=edges)
    try:
        report["witness"]=proof(images,q6,c,candidate,new,desk,noise,edges)
    except (ValueError,np.linalg.LinAlgError,cv2.error) as e:report["reject"]=str(e)
    return report


def assess(data,cam,observed=None):
    try:return solve(*data,cam,observed)
    except (ValueError,np.linalg.LinAlgError,cv2.error) as e:return dict(error=str(e))

