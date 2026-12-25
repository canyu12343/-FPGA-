"""Joint stereo fitting of a parcel with a common set of physical spans.

The per-view optimizers supply starting points. A non-converged observation
is never a single-view result. A separate joint solution can qualify only
by satisfying both independently measured depth fields and contours.
"""
import numpy as np
from .panels import need
from . import contour_covariance, span_check
from . import measure as m, fixed_session as fs, reference as ref


def physical(q,table,cam,shape):
    # Preserve the image shape. The developer optical fixtures also use HD.
    a=np.asarray(q,float)
    need(a.shape==(6,) and np.isfinite(a).all(),"bad_pose")
    c,R=ref.pose(a,ref.unpack(table))
    order=np.column_stack([(np.arange(8)&k)>0 for k in (2,4,1)])
    xyz=c+(order-.5)*a[3:]@R.T
    return m.geometry(a[3:],xyz,cam,center=c,sensor=shape[::-1])


def support_delta(x,y):
    # Hausdorff distance between two convex silhouettes, independently in
    # each eye. For convex polygons the maximum is attained at a vertex.
    import cv2
    def directed(a,b):
        a=np.asarray(a,dtype="f")
        b=cv2.convexHull(np.asarray(b,dtype="f"))
        return max(0.,max(-cv2.pointPolygonTest(b,(float(u),float(v)),True) for u,v in a))
    return max(max(directed(x[k],y[k]),directed(y[k],x[k])) for k in ("left","right"))


def prepare(value,data,cam):
    """No single measurement is released until the single optimizer converges."""
    need(value.get("box") is not None,"no_supported_pair")
    evidence=fs.depth_proof(value["box"],data,cam)
    return dict(value,depth_proof=evidence,standalone=bool(value.get("converged")))


def admit(first,second,solution,data1,data2,cam):
    need(first.get("depth_proof") and second.get("depth_proof"),"unconfirmed_planes")
    need(solution.get("previous") and solution.get("box"),"joint_fit_failed")
    need(np.allclose(solution["previous"]["dims"],solution["box"]["dims"],rtol=1.e-8,atol=.001),
         "mismatched_spans")
    # A plausible shared depth is not sufficient. Both independent projected
    # contours must survive sharing the spans. The existing independent
    # tangent fit uses a 3 px RMS limit. Use that as a *maximum* in both eyes.
    shifts=[support_delta(a["box"],b) for a,b in
            ((first,solution["previous"]),(second,solution["box"]))]
    need(max(shifts)<3.,"different_contours")
    approved=fs.verify_pair(first,second,dict(solution),data1,data2,cam)
    approved.update(individual_converged=[bool(x["standalone"]) for x in (first,second)],
                    contour_change_px=shifts,accuracy_verified=False)
    return approved


def single(frames,geom,back):
    fs.observe(frames,geom)
    f=frames[-1]
    geom.check(f)
    cam=m.camera(geom)
    data=m.planes(f)
    value,pack=ref.solve(data,cam,back)
    return prepare(value,data,cam),pack


def consistency(a,b,cam):
    shape=span_check.consistency(a,b,cam)
    projection=contour_covariance.consistency(a,b,cam)
    return dict(projection,independent=shape["compatible"],discrepancy=shape["discrepancy"])


def evidence(check,fit):
    # Use the same line likelihood as the optimizer, never the raw loss
    # divided by the number of pixels (it includes a log determinant).
    # If the point estimates disagree, inspect the extra cost of imposing
    # the three common dimensions on both observations. A coarse optical
    # correlation area is 4*pi*sigma^2. The per-view objective in desk_pair
    # already divides line loss by four. This is an engineering veto, not a
    # calibrated probability or proof that both pictures are the same item.
    need(check["compatible"],"incompatible_parcels")
    if check["independent"]:return "independent_spans"
    need(fit and fit.get("converged"),"did_not_converge")
    width=np.asarray(fit["blur"],float)
    delta=float(fit["loss_delta"])
    need(width.shape==(2,) and np.all((width>.38)&(width<1.95)) and np.isfinite(delta),
         "invalid_covariance")
    score=2.*max(delta,0.)/max(1.,np.pi*float(np.mean(width**2)))
    need(score<=16.2662362,"incompatible_parcels") # chi-square reference, 3 dof, .999
    return "common_profile"


def share(packs,cam):
    a,b=packs
    need(not all(np.array_equal(x,y) for x,y in zip(a[0],b[0],strict=True)),"duplicate_exposure")
    fit=ref.desk_pair.combine(packs,"original")
    boxes=[physical(p,u[1]["table"],cam,u[0][0].shape) for p,u in zip(fit["poses"],packs,strict=True)]
    return dict(box=boxes[1],previous=boxes[0],converged=bool(fit["converged"]),
                method="paired_fixed_empty",accuracy_verified=False),fit


def joint(a,b,cam,*,linked=False):
    need(linked is True,"confirm_same_box")
    first,pack1=a
    second,pack2=b
    need(fs.view_difference(first["box"],second["box"])>10.,"angle_difference")
    independent=consistency(pack1,pack2,cam)
    need(independent["compatible"],"incompatible_parcels")
    solution,fit=share((pack1,pack2),cam)
    source=evidence(independent,fit)
    return dict(admit(first,second,solution,pack1[0],pack2[0],cam),
                normalized_discrepancy=independent["discrepancy"],association=source)
