"""Separate single-wall measurement using the box solely to choose a search region.

No support plane, prior orientation or known sizes enter reconstruction. Each
eye first fits four independent optical lines. Metric scale and surface normal
come only from the original Q6 samples inside the two observed rectangles.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from geometry_v11 import panels,measure
from geometry_v11.panels import need
from geometry_v11.joint import lines
from geometry_v11.quality import seam_height


@dataclass(frozen=True)
class Line:
    equation: np.ndarray
    votes: int
    residual: float
    displacement: float


@dataclass(frozen=True)
class Face:
    corners: np.ndarray
    normal: np.ndarray
    axis: int
    scale: float
    area: float
    diagnostics: dict


def read_line(image,a,b,radius):
    """Estimate offset and rotation from a complete band, in this eye only."""
    length=np.linalg.norm(b-a)
    need(length>=18.,"edge_short")
    u=(b-a)/length
    n=np.array([-u[1],u[0]])
    t=np.linspace(-.4,.4,int(np.clip(length*.72,25,100)))
    mid=(a+b)*.5
    base=mid+(b-a)*t[:,None]
    x=np.arange(-radius-1.5,radius+1.51,.5)
    probe=base[:,None]+n*x[:,None]
    need(np.all((probe>=1.)&(probe<=[638.,478.])),"edge_clipped")
    profile=lines.sample(image,probe)
    contrast=profile[:,4:]-profile[:,:-4]
    coord=x[2:-2]
    peaks=np.nonzero((abs(contrast[:,1:-1])>abs(contrast[:,:-2]))&
                     (abs(contrast[:,1:-1])>=abs(contrast[:,2:]))&
                     (abs(contrast[:,1:-1])>3.))
    lane,col=peaks[0],peaks[1]+1
    need(len(col)>.4*len(t),"edge_weak")
    center=contrast[lane,col]
    sign=np.sign(center)
    c=abs(center)
    w=contrast[lane,col-1]*sign
    e=contrast[lane,col+1]*sign
    h=coord[col]+.25*(e-w)/np.maximum(2.*c-w-e,1.e-9)
    quality=np.clip(np.log1p(c/3.),0.,2.7)
    # Cast bounded signed votes for the intercept of a line at every slope.
    slopes=np.linspace(-min(radius*1.5,.18*length),min(radius*1.5,.18*length),33)
    bins=np.arange(-radius,radius+.01,.5)
    votes=np.zeros((len(slopes),len(bins)))
    index=(h-t[lane]*slopes[:,None]+radius)*2.
    start=np.floor(index).astype(int)
    for k in (start,start+1):
        ok=(k>=0)&(k<len(bins))
        i,j=np.nonzero(ok)
        np.add.at(votes,(i,k[ok]),(1.-abs(index[ok]-k[ok]))*sign[j]*quality[j])
    smoothed=cv2.GaussianBlur(votes,(9,1),1.65)
    i,j=np.unravel_index(np.argmax(abs(smoothed)),smoothed.shape)
    p=np.array([bins[j],slopes[i]])
    good=sign==np.sign(smoothed[i,j])
    x=np.stack([np.ones(len(lane)),t[lane]],axis=1)
    for gate in (2.,1.3,.85,.75):
        err=np.abs(x@p-h)
        weights=np.where(good & (err<2.*gate),quality/(1.+(err/gate)**2),0.)
        # At most one peak per strip contributes to the same line.
        best=np.zeros(len(t))
        np.maximum.at(best,lane,weights)
        use=(weights==best[lane])&(weights>0.)
        design=x[use]
        need(use.sum()>=.4*len(t) and np.ptp(design[:,1])>.53,"edge_short_support")
        lhs=design.T*weights[use]
        p=np.linalg.solve(lhs@design,lhs@h[use])
    residual=abs(design@p-h[use])
    need(np.median(residual)<.62 and np.ptp(t[lane[use]])>.58,"edge_scatter")
    need(abs(p[0])+.45*abs(p[1])<=radius,"edge_escape")
    normal=n-u*p[1]/length
    normal=normal/np.linalg.norm(normal)
    return Line(np.r_[normal,-normal@(mid+p[0]*n)],int(use.sum()),
                float(np.median(residual)),float(p[0]))


def quad(image,p):
    spans=np.linalg.norm(p-np.roll(p,1,axis=0),axis=1)
    radius=int(np.clip(np.ceil(.14*min(spans)),4,16))
    q=[read_line(image,a,b,radius) for a,b in zip(p,np.roll(p,-1,axis=0),strict=True)]
    homogeneous=np.stack([np.cross(q[i-1].equation,q[i].equation) for i in range(4)])
    need(min(abs(homogeneous[:,2]))>.35,"face_angle")
    v=homogeneous[:,:2]/homogeneous[:,2:]
    need(cv2.isContourConvex(v.astype('f')) and np.all((v>2.)&(v<[637.,477.])),"face_extent")
    return v,[line.residual for line in q]


def aspect(points,cam,eye):
    """From image lines alone. Calibrated pinhole H columns give side ratio."""
    normalized=(points-[cam["cx"]-eye*cam["d_cx"],cam["cy"]])/[cam["fx"],cam["fy"]]
    unit=np.float32([[0,0],[1,0],[1,1],[0,1]])
    H=cv2.getPerspectiveTransform(unit,normalized.astype("f"))
    length=np.linalg.norm(H[:,:2],axis=0)
    need(np.min(length)>1.e-7,"singular_plane")
    return [float(length[1]/length[0]),float(abs(H[:,0]@H[:,1])/np.prod(length))]


def interior(pair,q,stable,cam):
    masks=[]
    for p in pair:
        v=np.zeros_like(q,dtype="u1")
        cv2.fillConvexPoly(v,np.rint(16.*p).astype("i"),1,shift=4)
        masks.append(cv2.erode(v,np.ones((15,15),"u1")))
    y,x=np.nonzero((masks[0]!=0)&stable)
    disp=q[y,x].astype(float)/64.
    xr=np.rint(x-disp).astype(int)
    keep=(xr>=0)&(xr<640)&(masks[1][y,np.clip(xr,0,639)]!=0)&(disp>cam["d_cx"])
    need(keep.sum()>=150,"few_interior_codes")
    points=np.c_[x[keep],y[keep]].astype(float)
    code=disp[keep]-cam["d_cx"]
    # One row per occupied tile prevents a large textured patch dominating.
    rays=panels.rays(points,cam)
    tile=(points[:,0]//7+100*(points[:,1]//7)).astype("i")
    n=np.bincount(tile)
    valid=n>=8
    need(valid.sum()>=12,"few_tiles")
    def av(values):return np.bincount(tile,weights=values)[valid]/n[valid]
    A=np.stack([av(v) for v in rays.T],axis=1)
    d=av(code)
    need(np.linalg.cond(A)<250.,"ill_conditioned")
    w=np.ones(len(d))
    for _ in range(9):
        lhs=A.T*w
        plane=np.linalg.solve(lhs@A,lhs@d)
        delta=abs(A@plane-d)
        sigma=float(max(3./64.,np.median(delta)*1.4826))
        w=1./(1.+(delta/(1.75*sigma))**2)
    residual=abs(A@plane-d)
    need(np.median(residual)<.23 and np.mean(residual<.45)>.68,"plane_residual")
    return plane,dict(tiles=len(A),native_mad_px=float(np.median(residual)),
                      native_p90_px=float(np.percentile(residual,90)))


def estimate(pair,plane,cam):
    """Unproject the same boundary in each eye, independently of box orientation."""
    f=cam["fx"]
    B=cam["baseline_mm"]
    both=[]
    for eye,uv in enumerate(pair):
        ray=panels.rays(uv+[eye*cam["d_cx"],0.],cam)
        den=ray@plane
        need(min(den)>1.,"nonphysical_depth")
        z=(f*B-eye*B*plane[0])/den
        both.append((z[:,None]*ray)+[eye*B,0.,0.])
    together=np.stack(both)
    mean=together.mean(0)
    closure=np.linalg.norm(lines.projection(mean,cam)-pair,axis=2)
    along=mean[[1,2]]-mean[[0,3]]
    upright=mean[[3,2]]-mean[[0,1]]
    u=along.mean(0)
    v=upright.mean(0)
    w=np.linalg.norm(u)
    h=np.linalg.norm(v)
    orthogonal=abs(u@v)/(w*h)
    disagreement=max(np.linalg.norm(along[0]-along[1])/w,
                     np.linalg.norm(upright[0]-upright[1])/h)
    return mean,dict(width_mm=float(w),height_mm=float(h),
           orthogonality=float(orthogonal),opposing_edge_gap=float(disagreement),
           reproj_rms_px=float(np.mean(closure**2)**.5),reproj_max_px=float(closure.max()),
           aspect_from_plane=float(h/w),
           aspect_optical=[aspect(v,cam,i) for i,v in enumerate(pair)])


def optical(vertices,cam,eyes,sign,axis):
    i=int(sign)<<int(axis)
    j=i+(6^(1<<int(axis)))
    seed=lines.projection(vertices[[i,j,j+1,i+1]],cam)
    v,meta=zip(*(quad(img,s) for img,s in zip(eyes,seed,strict=True)),strict=True)
    return np.stack(v),meta,(i,j)


def apparent(pair,cam):
    """Audit only. Never admit a face on the basis of four disparities."""
    x,y=pair
    mean=x.copy()
    mean[:,1]=.5*(x[:,1]+y[:,1])
    code=x[:,0]-y[:,0]-cam["d_cx"]
    need(np.min(code)>1.,"bad_optical_disparities")
    a=panels.rays(mean,cam)
    plane=np.linalg.lstsq(a,code,rcond=None)[0]
    pts,obs=estimate(pair,plane,cam)
    return dict(**obs,row_max_px=float(max(abs(x[:,1]-y[:,1]))),
                error_max_px=float(max(abs(code-a@plane))),used_for_measurement=False)


def examine(pair,meta,cam,observed,axis):
    plane,stats=interior(pair,*observed,cam)
    corners,report=estimate(pair,plane,cam)
    area=float(np.mean([cv2.contourArea(p.astype("f")) for p in pair]))
    accepted=(report["orthogonality"]<.05 and report["opposing_edge_gap"]<.07 and
              report["reproj_rms_px"]<.75 and report["reproj_max_px"]<1.5)
    details=dict(accepted=accepted,area_px=area,line_residual=meta,**stats,**report)
    return Face(corners,plane/np.linalg.norm(plane),3-int(axis),float(corners[:,2].mean()),area,details)


def faces(model,cam,eyes,observed):
    vertices=np.asarray(model["corners"])
    reports=[]
    accepted=[]
    for sign,axis in zip(*np.nonzero(lines.facing(vertices,cam))):
        if axis==0:continue
        diagnostic=None
        try:
            pair,meta,(i,j)=optical(vertices,cam,eyes,sign,axis)
            try:diagnostic=apparent(pair,cam)
            except measure.NUMERIC:pass
            # A nearly edge-on lid exposes two parallel step candidates at
            # a separation comparable to the filter support. Do not assign
            # the rear silhouette as the top edge of a vertical panel.
            pose=seam_height.Pose.read(vertices,cam)
            edge=seam_height.Wall(i,j,0.,0.)
            need(seam_height.separable(pose,edge),"unresolved_roof")
            face=examine(pair,meta,cam,observed,axis)
        except measure.NUMERIC as exc:
            reports.append(dict(axis=3-int(axis),accepted=False,reason=str(exc)[:74],optical=diagnostic))
            continue
        reports.append(dict(axis=face.axis,optical=diagnostic,**face.diagnostics))
        if face.diagnostics["accepted"]:accepted.append(face)
    return sorted(accepted,key=lambda f:-f.area),reports
