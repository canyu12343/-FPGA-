"""Physical box fitting. Heights stay geometric; photometric peaks cannot replace H."""
import cv2
import numpy as np
import metrology_v5 as v5
import metrology_v6 as v6
from plane_model_v7 import rays_for, select_support_plane, classify_surface_points, mad
from silhouette_v71 import fit_visible_hull,seed_from_surfaces


from phase_bias_v8 import correct_height


def measure_box_v8(left, right, disp_q, *, fx, fy, cx, cy, baseline_mm, frac=6,
                   d_cx=0., conf_u8=None, prior=None, refine=True):
    if left.shape!=right.shape or left.shape!=disp_q.shape or min(fx,fy,baseline_mm)<=0:
        raise ValueError("calibration or image shape")
    if min(left.shape)<480:
        return dict(valid=False,reject_reason="thumbnail_diagnostic_only")
    if not np.isfinite([fx,fy,cx,cy,baseline_mm,d_cx]).all() or frac not in (4,6):
        raise ValueError("invalid calibration")
    disp,valid,raw,weights=v6.canonicalize_pair(disp_q,frac,d_cx,conf_u8,True)
    if conf_u8 is not None:
        valid &= (conf_u8 & 16)==0
    fb=fx*baseline_mm
    valid &= (disp>fb/4500)&(disp<fb/120)
    rays=rays_for(left.shape,fx,fy,cx,cy)
    try:
        plane=select_support_plane(rays,disp,valid,weights,fb,prior)
        hmap,mask=classify_surface_points(plane,disp,valid,left)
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
        cam=(fx,fy,cx,cy,baseline_mm,d_cx)
        phase={"reason":"shallow"}
        if shallow:
            q,side=seed_from_surfaces(rays,disp,hmap,mask,fb,basis,plane["noise"]*b/np.median(disp[mask]))
        else:
            # Intersect each ray with its measured surface, then project orthogonally.
            sel=mask & (hmap>.60*H) & (hmap<1.35*H)
            if prior is None:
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
            # No scene, distance, box dimensions, truth or side labels enter this solver.
            deep = inside & top & sel
            H,phase=correct_height(disp, valid, rays, deep,n,b,H,fb,d_cx)
            pts=rays[sel]*((H-b)/(rays[sel]@n))[:,None]
            xy=pts@basis
            angle=np.deg2rad(cv2.minAreaRect(xy.astype('f'))[2])
            def rot(a):
                return np.array([[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]])
            lo,hi=np.percentile(xy@rot(angle),[1,99],axis=0)
            size=(hi-lo)/.98
            if np.min(size)<5: raise ValueError("degenerate_box")
            dims,da,edges=v5.edgefit_v5(left,right,hmap.astype('f'),tol/3,n,b,H,ex,ey,
                                       (hi+lo)/2,size,rot(angle),*cam)
            if not np.all(np.isfinite(dims)) or min(dims)<5: raise ValueError("invalid_edges")
            angle+=np.deg2rad(da)
            center=np.array([np.mean([e["coord_mm"] for e in edges if e["axis"]==i]) for i in (0,1)])@rot(angle).T
            q=np.array([*center,angle,*dims,H])
            side=np.empty((0,2))
        info=dict(accepted=False)
        if refine:
            try:
                q,info=fit_visible_hull((left,right),q,basis,n,b,cam,side)
            except ValueError as exc:
                if shallow: raise
                info=dict(accepted=False,reason=str(exc))
        if shallow and not info["accepted"]: raise ValueError("unconfirmed_silhouette")
        L,W=sorted(q[3:5],reverse=True)
        V=L*W*q[5]
        if not np.isfinite(V) or V<=0: raise ValueError("invalid_solution")
        if shallow and (min(q[3:5])*fx/np.median(fb/disp[mask])<10 or q[5]>=b):
            raise ValueError("underconstrained_side_faces")
        return dict(valid=True,L_mm=L,W_mm=W,H_mm=q[5],volume_mm3=V,volume_cm3=V/1000,
                    plane_n=n.tolist(),plane_d=float(b),sigma_H_mm=float(mad(hmap[top])),
                    desk_noise_px=plane["noise"],top_points=int(top.sum()),fit=info,phase=phase,
                    center_table_mm=q[:2].tolist(),yaw_rad=q[2],dims_xy_mm=q[3:5].tolist())
    except (ValueError,np.linalg.LinAlgError) as exc:
        return dict(valid=False,reject_reason=str(exc))

