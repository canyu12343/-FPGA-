"""Physical box fitting. Heights stay geometric; photometric peaks cannot replace H."""
import cv2
import numpy as np
import metrology_v5 as v5
import metrology_v6 as v6
import plane_model_v7 as original
from plane_model_v7 import rays_for, mad
from surface_geometry_v7 import select_support_plane, classify_surface_points, foreground_mask, surface_solution
from cuboid_solver_v7 import fit_cuboid_robust


def _interior_solution(left, right, disp_q, *, fx, fy, cx, cy, baseline_mm, frac=6,
                   d_cx=0., conf_u8=None, prior=None, refine=True):
    if left.shape!=right.shape or left.shape!=disp_q.shape or min(fx,fy,baseline_mm)<=0:
        raise ValueError("calibration or image shape")
    disp,valid,raw,weights=v6.canonicalize_pair(disp_q,frac,d_cx,conf_u8,True)
    if conf_u8 is not None:
        valid &= (conf_u8 & 16)==0
    fb=fx*baseline_mm
    valid &= (disp>fb/4500)&(disp<fb/120)
    rays=rays_for(left.shape,fx,fy,cx,cy)
    try:
        plane=original.select_support_plane(rays,disp,valid,weights,fb,prior)
        hmap,mask=original.classify_surface_points(plane,disp,valid,left)
        n,b=plane["n"],plane["d"]
        shallow=abs(n[2])<.72
        # Estimate parallel top from the interior, not the entire visible front wall.
        rad=cv2.distanceTransform(mask.astype('uint8'),cv2.DIST_L2,5)
        inside=mask & (rad>min(5.,.42*rad.max())) & raw
        if inside.sum()<30: inside=mask & (rad>=1)
        if inside.sum()<24: raise ValueError("few_surface_points")
        vals=hmap[inside]
        level=np.percentile(hmap[mask],85) if shallow else np.median(vals)
        tol=np.clip(3*plane["noise"]*b/np.median(disp[inside]),2.,max(3.,.18*level))
        if shallow:
            top=mask & (abs(hmap-level)<max(tol,.12*level))
        else:
            top=inside & (abs(hmap-level)<max(tol,.08*level))
        if top.sum()<16: raise ValueError("insufficient_top")
        H=float(np.median(hmap[top]))
        if H<=5 or H>=b: raise ValueError("height_out_of_range")
        ex=np.cross(n,[1.,0.,0.])
        ex/=np.linalg.norm(ex)
        ey=np.cross(n,ex)
        basis=np.column_stack((ex,ey))
        # Intersect each ray with its measured surface, then project orthogonally.
        sel=mask & (hmap>.60*H) & (hmap<1.35*H)
        if not shallow and prior is None:
            # Use the established joint-H interior estimator only where a
            # separate disparity-plane fit confirms the same support.
            base=v6.fit_parallel_planes(disp,valid,valid,valid.astype(float),fx,fy,cx,cy,baseline_mm,
                z_min_mm=120.,z_max_mm=4500.,enable_joint_H=True)
            if (base["valid"] and base["n"]@n>.9998 and abs(base["d"]-b)<.012*b
                and abs(base["height"]-H)<max(3,2*tol)):
                n,b,H=base["n"],base["d"],base["height"]
                hmap=base["h_map"]
                sel=(hmap>H*.68)&base["mask"]
                ex=np.cross(n,[1.,0.,0.])
                ex/=np.linalg.norm(ex)
                ey=np.cross(n,ex)
                basis=np.column_stack((ex,ey))
                tol=base["sig_noise"]*3
        if shallow:
            # Trim spurious far pixels from the orthogonal projection.
            sel &= abs(hmap-H)<max(.18*H,tol)
            pts=rays[sel]*(fb/disp[sel,None])
        else:
            pts=rays[sel]*((H-b)/(rays[sel]@n))[:,None]
        if len(pts)<3 or not np.isfinite(pts).all():
            raise ValueError("empty_footprint")
        xy=pts@basis
        center=np.median(xy,axis=0)
        dist=np.linalg.norm(xy-center,axis=1)
        if shallow: xy=xy[dist<=np.percentile(dist,93)]
        if len(xy)<3 or not np.isfinite(xy).all():
            raise ValueError("empty_footprint")
        angle=np.deg2rad(cv2.minAreaRect(xy.astype('f'))[2])
        def rot(a):
            return np.array([[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]])
        lo,hi=np.percentile(xy@rot(angle),[1,99],axis=0)
        size=(hi-lo)/.98
        if np.min(size)<5: raise ValueError("degenerate_box")
        cam=(fx,fy,cx,cy,baseline_mm,d_cx)
        dims,da,edges=v5.edgefit_v5(left,right,hmap.astype('f'),tol/3,n,b,H,ex,ey,
                                   (hi+lo)/2,size,rot(angle),*cam)
        if not np.all(np.isfinite(dims)) or min(dims)<5: raise ValueError("invalid_edges")
        angle+=np.deg2rad(da)
        center=np.array([np.mean([e["coord_mm"] for e in edges if e["axis"]==i]) for i in (0,1)])@rot(angle).T
        q=np.array([*center,angle,*dims,H])
        info=dict(accepted=False)
        if refine:
            q,info=fit_cuboid_robust([im.astype('f') for im in (left,right)],q,basis,n,b,cam,hmap[top])
        L,W=sorted(q[3:5],reverse=True)
        V=L*W*q[5]
        if not np.isfinite(V) or V<=0: raise ValueError("invalid_solution")
        if shallow and (not info["accepted"] and
                        (info.get("edges",0)<5 or info.get("before",2.)>.60)):
            raise ValueError("unconfirmed_silhouette")
        if shallow and (np.min(size)*fx/np.median(fb/disp[sel])<10 or
                        np.max(np.abs(dims-size)/size)>.50 or H<2*tol):
            raise ValueError("underconstrained_side_faces")
        return dict(valid=True,L_mm=L,W_mm=W,H_mm=q[5],volume_mm3=V,volume_cm3=V/1000,
                    plane_n=n.tolist(),plane_d=float(b),sigma_H_mm=float(mad(hmap[top])),
                    desk_noise_px=plane["noise"],top_points=int(top.sum()),fit=info,
                    center_table_mm=q[:2].tolist(),yaw_rad=q[2],dims_xy_mm=q[3:5].tolist())
    except (ValueError,np.linalg.LinAlgError) as exc:
        return dict(valid=False,reject_reason=str(exc))



def _solve(left,right,disp_q,*,fx,fy,cx,cy,baseline_mm,frac=6,
                   d_cx=0.,conf_u8=None,prior=None,refine=True):
    if not np.isfinite([fx,fy,cx,cy,baseline_mm,d_cx]).all() or frac not in (4,6):
        raise ValueError("invalid camera or disparity scale")
    seed=_interior_solution(left,right,disp_q,fx=fx,fy=fy,cx=cx,cy=cy,
                            baseline_mm=baseline_mm,frac=frac,d_cx=d_cx,conf_u8=conf_u8,
                            prior=prior,refine=refine)
    if not refine:return seed
    # Preserve the parallel-plane estimator on well-observed, steep views.
    if seed["valid"] and abs(seed["plane_n"][2])>=.72 and seed["fit"].get("accepted"):
        return seed
    disp,valid,_,weights=v6.canonicalize_pair(disp_q,frac,d_cx,conf_u8,True)
    if conf_u8 is not None: valid &= (conf_u8&16)==0
    fb=fx*baseline_mm
    valid &= (disp>fb/12000)&(disp<fb/120)
    rays=rays_for(left.shape,fx,fy,cx,cy)
    try:
        sol=surface_solution(left,right,(fx,fy,cx,cy,baseline_mm,d_cx),rays,disp,
                             valid,weights,prior,refine)
    except (ValueError,np.linalg.LinAlgError) as exc:
        if seed["valid"] and abs(seed["plane_n"][2])>=.72:
            if (seed["sigma_H_mm"]>.12*seed["H_mm"] or
                str(exc) in ("clipped_hull","clipped_surface","non_cuboid") or
                (not seed["fit"].get("accepted") and seed["fit"].get("before",0)>.85)):
                return dict(valid=False,reject_reason="inconsistent_surface")
            seed["surface_warning"]=str(exc)
            return seed
        return dict(valid=False,reject_reason=str(exc))
    if seed["valid"] and abs(seed["plane_n"][2])>=.72:
        if np.dot(seed["plane_n"],sol["plane_n"])<.9998:return seed
        # Do not replace a good steep-view seed on numerical jitter.
        if max(abs(sol[k]/seed[k]-1) for k in ("L_mm","W_mm","H_mm"))<.02:
            return seed
    return sol


def measure_box_v7(left,right,disp_q,*,fx,fy,cx,cy,baseline_mm,frac=6,
                   d_cx=0.,conf_u8=None,prior=None,refine=True):
    if left.ndim!=2 or left.shape!=right.shape or left.shape!=disp_q.shape:
        raise ValueError("image_shape")
    if conf_u8 is not None and conf_u8.shape!=left.shape:
        raise ValueError("confidence_shape")
    if prior is not None:
        prior=np.asarray(prior,dtype=np.float64)
        if prior.shape!=(3,) or not np.isfinite(prior).all() or np.linalg.norm(prior)==0:
            raise ValueError("bad_plane")
    result=_solve(left,right,disp_q,fx=fx,fy=fy,cx=cx,cy=cy,baseline_mm=baseline_mm,
                  frac=frac,d_cx=d_cx,conf_u8=conf_u8,prior=prior,refine=refine)
    if min(left.shape)<480:
        return dict(valid=False,reject_reason="diagnostic_resolution",diagnostic=result)
    # Preserve raw numerical estimates for paired regression. The workstation
    # must use the existing independent measurement_gate before any display.
    result["publishable"]=bool(result.get("valid") and result.get("fit",{}).get("accepted")
        and not result.get("surface_warning") and not (
            abs(result["plane_n"][2])>=.72 and result["fit"].get("change_fraction",0)>.015))
    return result
