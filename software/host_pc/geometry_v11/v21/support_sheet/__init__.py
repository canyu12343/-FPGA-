"""Optional fixed-floor reference. No images, scale or poses from the target.

The caller supplies two independent stereo observations of a known flat
checkerboard on the support, then removes it. Intrinsics, baseline and Q6
are never modified. A later observed floor can veto this reference.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from scipy.optimize import least_squares

from ... import panels
from ...panels import need
from ...v20 import hd_probe
from ..support_fit.kinematic import Pose
from . import grid


def _camera(camera):
    cam = hd_probe.camera(camera)
    return tuple(sorted(cam.items()))


def _grid(step):
    need(type(step) in (int,float) and np.isfinite(step) and 0.<step<100.,
         'bad_physical_pitch')
    x,y = np.meshgrid(np.arange(-4,5),np.arange(-2.5,3.))
    return np.c_[x.ravel(),y.ravel(),np.zeros(54)]*step


def _intrinsic(cam, eye):
    return np.array([[cam['fx'],0.,cam['cx']-eye*cam['d_cx']],
                     [0.,cam['fy'],cam['cy']],[0.,0.,1.]])


def detect(image, cam):
    """Order far row to near row, with the long edge approximately horizontal."""
    need(type(image) is np.ndarray and image.dtype==np.uint8 and
         image.shape==(cam['height'],cam['width']),'image_grid')
    coarse = grid.localize(image)
    _check(coarse,cam)
    return grid.refine(image,coarse)


def _check(pts,cam):
    need(pts.shape==(54,2) and np.isfinite(pts).all(),'non_finite_corners')
    size = np.array([cam['width'],cam['height']])
    need((pts>=6.).all() and (pts<size-6.).all(),'sheet_at_border')
    mesh = pts.reshape(6,9,2)
    a,b = np.diff(mesh,axis=1)[:-1],np.diff(mesh,axis=0)[:,:-1]
    area = a[...,0]*b[...,1]-a[...,1]*b[...,0]
    need((a[...,0]>0.).all() and (b[...,1]>0.).all() and
         np.min(area/np.maximum(np.linalg.norm(a,axis=2),1.e-8))>3.,
         'foreshortened_grid')


@dataclass(frozen=True)
class Plane:
    camera: tuple
    pitch: float
    n: tuple
    h: float
    center: tuple
    rms: float


def estimate(left, right, camera, cell_mm):
    """Jointly fit *one* physical plane pose to 54+54 observed corners."""
    signature = _camera(camera)
    cam = dict(signature)
    l,r = np.asarray(left,float),np.asarray(right,float)
    for image in (l,r):
        _check(image,cam)
    need(np.percentile(abs(l[:,1]-r[:,1]),95)<.5 and
         np.min(l[:,0]-r[:,0]-cam['d_cx'])>0.,'epipolar_mismatch')
    xyz = _grid(cell_mm)
    k1,k2 = _intrinsic(cam,0),_intrinsic(cam,1)
    success,rv,tv = cv2.solvePnP(xyz,l,k1,None,flags=cv2.SOLVEPNP_ITERATIVE)
    need(success,'pnp_failed')
    shift = np.array([cam['baseline_mm'],0.,0.])

    def project(p):
        a,ja = cv2.projectPoints(xyz,p[:3],p[3:],k1,None)
        b,jb = cv2.projectPoints(xyz,p[:3],p[3:]-shift,k2,None)
        residual = np.vstack([a[:,0]-l,b[:,0]-r]).reshape(-1)
        return residual,np.vstack([ja[:,:6],jb[:,:6]])

    fit = least_squares(lambda p:project(p)[0],np.r_[rv.ravel(),tv.ravel()],
                        jac=lambda p:project(p)[1],x_scale='jac',
                        loss='soft_l1',f_scale=.25,max_nfev=32)
    need(fit.success and np.isfinite(fit.x).all(),'sheet_fit')
    rot,_ = cv2.Rodrigues(fit.x[:3])
    t = fit.x[3:]
    n = -rot[:,2]
    h = float(-n@t)
    need(np.min(xyz@rot[2]+t[2])>0. and n[1]<-.45 and n[2]<-.04 and
         60.<h<4500.,'not_on_floor')
    e = np.linalg.norm(fit.fun.reshape(2,54,2),axis=2)
    rms = float(np.sqrt(np.mean(e**2)))
    need(rms<.35 and np.max(e)<1.,'sheet_reprojection')
    return Plane(signature,float(cell_mm),tuple(n),h,tuple(t),rms)


def observe(pair, camera, cell_mm):
    """The only image input is a pair of rectified, empty-site views."""
    cam = dict(_camera(camera))
    need(isinstance(pair,(tuple,list)) and len(pair)==2,'two_eyes_required')
    return estimate(detect(pair[0],cam),detect(pair[1],cam),cam,cell_mm)


@dataclass(frozen=True)
class Reference:
    camera: tuple
    normal: tuple
    height: float
    pitch: float
    spread_deg: float
    spread_mm: float

    def contact(self, model, camera):
        """Test how much scale would change under *exact* ground contact.

        Rays from the rig midpoint stay fixed. This hypothesis must still
        pass both original images, depth halves and the last exposure.
        """
        need(_camera(camera)==self.camera,'camera_changed')
        p = Pose.from_vertices(model['corners'])
        n = np.asarray(self.normal)
        need(np.dot(n,p.axes[0])>1.-1.e-6,'tilted_prism')
        mid = np.array([camera['baseline_mm']*.5,0.,0.])
        bottom = p.center-.5*p.spans[0]*p.axes[0]
        denom = -n@(bottom-mid)
        need(denom>0.,'invalid_contact')
        ratio = float((self.height+n@mid)/denom)
        need(abs(ratio-1.)<.03,'scale_conflict')
        seated = Pose(mid+ratio*(p.center-mid),p.axes,p.spans*ratio)
        return dict(seated.model(camera),method=model['method']),ratio

    def checked_chart(self, chart, meta):
        """Only accept against a newly and independently reconstructed floor."""
        need(_camera(chart.cam)==self.camera,'camera_changed')
        n,h = np.asarray(self.normal,float),self.height
        need(n.shape==(3,) and np.isfinite(n).all() and abs(n@n-1.)<1e-6 and
             n[1]<-.45 and n[2]<-.04 and 60.<h<4500.,'invalid_reference')
        cam = dict(self.camera)
        need(np.dot(n,chart.n)>np.cos(np.radians(1.0)) and
             abs(h-chart.h)<.03*h,'site_moved')
        uv = np.array([[x,y] for x in (0.,cam['width']-1.)
                       for y in (cam['height']/2.,cam['height']-1.)])
        fb = cam['fx']*cam['baseline_mm']
        err = abs(panels.rays(uv,cam) @ (n/h-chart.n/chart.h))*fb
        need(float(err.max())<=max(.5,3.*meta['sigma_px']),'reference_depth_conflict')
        return type(chart)((n,h),cam)


def combine(first,second):
    """Require two distinct centre estimates with consistent support."""
    need(first.camera==second.camera and first.pitch==second.pitch,'different_setup')
    need(np.linalg.norm(np.subtract(first.center,second.center))>2.*first.pitch,
         'move_sheet')
    normals = np.asarray((first.n,second.n))
    angle = float(np.degrees(np.arccos(np.clip(normals[0]@normals[1],-1.,1.))))
    mean = .5*(first.h+second.h)
    dh = abs(first.h-second.h)
    need(angle<.25 and dh<.012*mean,'inconsistent_sheet')
    n = panels.unit(normals.sum(0))
    return Reference(first.camera,tuple(n),mean,first.pitch,angle,dh)
