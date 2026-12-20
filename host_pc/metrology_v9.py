"""Experimental passive geometry. Raw and releasable outputs are independent.

No labels, distance bins, camera control or file access are accepted as inputs.
No missing or rejected depth sample is synthesized. The image-only term acts on
six rigid cuboid parameters and the common blur, never on the disparity raster.
"""
import numpy as np
import cv2
import observed_cuboid_v9 as base
import outline_statistics_v9 as optics
from metrology_v6 import canonicalize_pair
from plane_model_v7 import mad
from silhouette_v71 import project


def support_after_update(q,n,b,basis,cam,disp,frac,conf,noise):
    """Re-evaluate raw stereo evidence inside the proposed left silhouette."""
    uv=project(q,n,b,basis,cam,0)
    h,w=disp.shape
    x0,y0=np.maximum(np.floor(uv.min(axis=0)-2).astype(int),0)
    x1,y1=np.minimum(np.ceil(uv.max(axis=0)+3).astype(int),[w,h])
    if x1-x0<4 or y1-y0<4:raise ValueError("tiny_projection")
    mask=np.zeros((y1-y0,x1-x0),np.uint8)
    poly=cv2.convexHull(np.rint((uv-[x0,y0])*16).astype('i'))
    cv2.fillConvexPoly(mask,poly,1,shift=4)
    dist=cv2.distanceTransform(mask,cv2.DIST_L2,5)
    region=dist>min(4.5,.28*dist.max())
    crop=np.s_[y0:y1,x0:x1]
    c=conf[crop] if conf is not None else None
    d,keep,_,_=canonicalize_pair(disp[crop],frac,cam[5],c,True)
    if c is not None:keep&=(c&16)==0
    fb=cam[0]*cam[4]
    keep&=(d>fb/12000)&(d<fb/120)
    inside=keep&region
    rays=base.camera_rays((h,w),*cam[:4])[crop][inside].astype(float)
    obs=d[inside]
    if len(obs)<40:raise ValueError("insufficient_raw_interior")
    estimate=base.entrance(q,rays,fb,basis,n,b)
    diff=abs(estimate-obs)
    depth_fraction=float(np.mean(diff<3*noise))
    height=b+fb*(rays@n)/obs
    top=abs(height-q[5])<np.maximum(.2,3*noise*b/obs)
    top_sigma=float(mad(height[top])) if top.any() else None
    return dict(valid_px=len(obs),coverage=float(len(obs)/np.count_nonzero(region)),
                depth_p50_px=float(np.median(diff)),support=depth_fraction,
                top_points=int(top.sum()),sigma_H_mm=top_sigma,depth_mm=float(fb/np.median(obs)))


def measure_box_v9(left,right,disp_q,*,fx,fy,cx,cy,baseline_mm,d_cx=0.,frac=6,conf_u8=None,prior=None,empty_pair=None,numeric="reference"):
    """Propose using observed surfaces. Apply optical fit only with two views.
    A supplied independent live reference selects the original two-view reference
    solve. The field benchmark intentionally never uses its empty_ref that way.
    """
    cam=(fx,fy,cx,cy,baseline_mm,d_cx)
    observed=base.measure(left,right,disp_q,fx=fx,fy=fy,cx=cx,cy=cy,baseline_mm=baseline_mm,
                          d_cx=d_cx,frac=frac,conf_u8=conf_u8,prior=prior,empty_pair=empty_pair,numeric=numeric)
    if not observed["valid"] or empty_pair is not None:return observed
    n=np.asarray(observed["plane_n"])
    b=observed["plane_d"]
    ex=np.cross(n,[1.,0.,0.])
    ex/=np.linalg.norm(ex)
    basis=np.column_stack((ex,np.cross(n,ex)))
    q=np.r_[observed["center_table_mm"],observed["yaw_rad"],observed["dims_xy_mm"],observed["H_mm"]]
    fit=observed["fit"].copy()
    reasons=list(fit.get("veto",[]))
    height=fit.get("alignment",{})
    precise=height.get("sigma_mm") if height.get("used") else None
    try:
        edges=[optics.separations(project(q,n,b,basis,cam,e)) for e in (0,1)]
        # One FWHM for this optical initialization. This lock supplies no
        # additional confidence to the final sensitivity calculation.
        ambiguous=bool(precise is None and np.minimum(*edges)[2]<2.355*.85)
        term=None
        if not ambiguous and precise is None and height.get("sigma_mm",np.inf)<.05*q[5]:
            term=(height["height"],max(.025,height["sigma_mm"]))
        result,report=optics.refine((left,right),q,n,b,basis,cam,precise,term,keep_height=ambiguous,numeric=numeric)
        report["ambiguous"]=ambiguous
        support=support_after_update(result,n,b,basis,cam,disp_q,frac,conf_u8,observed["desk_noise_px"])
    except (ValueError,np.linalg.LinAlgError,cv2.error) as error:
        # Preserve the numeric proposal for diagnostics, never for display.
        fit["veto"]=reasons+["optical_fit_unavailable"]
        fit["optical_error"]=str(error)
        fit["accepted"]=False
        return dict(observed,publishable=False,fit=fit,route="proposal_only")
    L,W=sorted(result[3:5],reverse=True)
    H=result[5]
    V=L*W*H
    if min(L,W,H)<=3 or not np.isfinite(result).all():
        return dict(valid=False,publishable=False,reject_reason="invalid_optical_solution")
    z=support["depth_mm"]
    requirement=1. if z<750 else 1.5 if z<1500 else 2. if z<2500 else 3.
    if ambiguous:reasons.append("unresolved_height")
    if min(report["gains"])<=0:reasons.append("single_view_gain")
    if not .46<report["sigma"]<1.6:reasons.append("optical_blur")
    if max(report["sigma_pct"])>requirement:reasons.append("uncertainty")
    if support["coverage"]<.50 or support["support"]<=.60:reasons.append("raw_depth")
    if support["top_points"]<20:reasons.append("raw_roof")
    if W*fx/z<5:reasons.append("unresolved_width")
    fit["veto"]=reasons
    fit["proposal_q"]=q.tolist()
    fit["statistics"]=report
    fit["observed_depth"]=support
    fit["accepted"]=bool(fit["accepted"] and not reasons)
    fit["change_fraction"]=float(max(fit.get("change_fraction",0),np.max(abs(result[3:]/q[3:]-1))))
    return dict(observed,publishable=not reasons,L_mm=float(L),W_mm=float(W),H_mm=float(H),
                volume_mm3=float(V),volume_cm3=float(V/1000),sigma_H_mm=support["sigma_H_mm"],
                top_points=support["top_points"],fit=fit,route="observed_strips",
                center_table_mm=result[:2].tolist(),yaw_rad=float(result[2]),dims_xy_mm=result[3:5].tolist())
