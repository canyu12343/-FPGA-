"""Shape observability from projected supporting lines, separating pose and size.

An optical width is assigned to an entire line, not to every pixel on it.
This model quantifies first-order geometric ambiguity, not absolute accuracy.
"""
import numpy as np
import cv2
from .panels import need
from .span_check import independent
from rigid_kernels_v9 import project_jacobian
from silhouette_seed_v10 import unpack


def marginal(bundle,cam):
    model=bundle[-1]
    p=np.asarray(model["fit"],float)
    support=unpack(bundle[1]["table"])
    system=[]
    for e in range(2):
        xy,J=project_jacobian(p,*support,e)
        idx=cv2.convexHull(np.ascontiguousarray(xy,"f"),returnPoints=False).ravel()
        need(4<=len(idx)<=6,"degenerate_projection")
        for a,b in zip(idx,np.roll(idx,1)):
            v=xy[b]-xy[a]
            r=np.linalg.norm(v)
            if r<1.:continue
            n=np.array([-v[1],v[0]])/r
            # Integrate the square of the derivative of normal displacement
            # along one segment. Offset and tilt have weights 1 and 1/12.
            system.append(n@(J[a]+J[b])*.5)
            system.append(n@(J[a]-J[b])/np.sqrt(12.))
    M=np.asarray(system)
    need(M.shape[0]>=6,"insufficient_lines")
    nuisance,spans=M[:,:3],M[:,3:]
    free=spans-nuisance@np.linalg.lstsq(nuisance,spans,rcond=None)[0]
    _,sv,V=np.linalg.svd(free,full_matrices=False)
    need(sv[-1]>1.e-9,"singular_lines")
    # One optical width per resolved line. Separation of pose and scale
    # lets W/H interact when two source axes almost coincide in the image.
    var=float(model["stats"]["blur"])**2
    lengths,diag=independent(bundle,cam)
    order=np.r_[np.argsort(-p[3:5]),2]
    B=V[:,order]
    return lengths,(B.T*(var/sv**2))@B+np.diag(diag)


def consistency(a,b,cam):
    x,U=marginal(a,cam)
    y,V=marginal(b,cam)
    err=x-y
    q=float(err@np.linalg.solve(U+V,err))
    need(np.isfinite(q) and q>=0,"invalid_covariance")
    # 99% chi-square reference for the three projected spans. The nonlinear
    # optical model does not imply exact frequentist coverage on real parcels.
    return dict(score=q,compatible=bool(q<=11.34486673),
                discrepancy=(np.abs(err)/np.sqrt(np.diag(U+V))).tolist())
