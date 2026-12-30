"""Three left-camera silhouettes and observed Q6. No measured distances or dimensions.

Each observation has three ordered feet (left, near fold, right) and their
tops, all in the left rectified image. Height is the dimensionless unit.
Only the FPGA disparities and registered optics can determine the scale.
"""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class Shape:
    params: np.ndarray
    residual_px: float
    near_depth_change: float


@dataclass(frozen=True)
class Result:
    sides: np.ndarray
    center_mm: np.ndarray
    bias_px: float
    spread: float


def require(value, reason):
    if not value:
        raise ValueError(reason)


def basis(params):
    pitch, roll = params[..., 3], params[..., 4]
    c, s = np.cos(roll), np.sin(roll)
    a, b = np.cos(pitch), np.sin(pitch)
    right = np.stack([c, s, 0*c], -1)
    down = np.stack([-s*a, c*a, b], -1)
    front = np.stack([s*b, -c*b, a], -1)
    return right, down, front


def points(params):
    """Return foot and top rows for three visits. Also accepts a parameter batch."""
    r, n, k = (e[..., None, :] for e in basis(params))
    x, z, theta = (params[..., i::3, None] for i in (5,6,7))
    l, w, h = (params[..., i, None, None] for i in (0,1,2))
    foot = x*r+h*n+z*k
    a, b = np.cos(theta), np.sin(theta)
    edge = np.stack((foot+l*(-a*r+b*k), foot, foot+w*(b*r+a*k)), -2)
    return np.stack((edge, edge-n[...,None,:]), -3)


def bare(params, xy):
    g = points(params)
    require(np.min(g[..., 2]) > .05, 'behind')
    return (g[..., :2]/g[..., 2:]-xy).reshape(params.shape[:-1]+(-1,))


def seed(xy):
    # A loose initial pose, estimated lengths from angular spans. Every pose
    # is re-estimated. No pitch, support height, pivot or turn-angle input.
    params = np.zeros(14)
    params[3] = np.radians(12.)
    params[7::3] = np.pi/4
    _, n, k = basis(params)
    v = xy[:, :, :, 1]
    depths = (n[1]-v[:,1]*n[2])/(v[:,0]-v[:,1])
    rays = np.concatenate([xy[:,0], np.ones((3,3,1))], -1)
    approx = rays*depths[...,None]
    params[:2] = np.median(abs(np.diff(xy[:,0,:,0],axis=1))*depths[:,1,None], axis=0)*np.sqrt(2.)
    params[2] = np.median(approx@n)
    params[5::3], params[6::3] = approx[:,1,0], approx[:,1]@k
    return params


def optical(xy_px, principal, focal):
    xy = (np.asarray(xy_px, float)-principal)/focal
    require(xy.shape == (3,2,3,2) and np.isfinite(xy).all(), 'wrong_order')
    require(np.all(np.diff(xy[:,0,:,0],axis=1)*focal > 6.) and
            np.all((xy[:,0,:,1]-xy[:,1,:,1])*focal > 10.), 'short_edge')
    p = seed(xy)
    eye = np.eye(len(p))
    scale = .5/focal
    loss = lambda v: np.hypot(v, scale).sum()
    damping = 1.e-4
    r = bare(p,xy)
    for _ in range(30):
        step = 1.e-6*np.maximum(1.,np.abs(p))
        jac = ((bare(p+eye*step,xy)-bare(p-eye*step,xy))/(2*step[:,None])).T
        h = jac.T*(scale/np.hypot(scale, r))
        gram = h@jac
        delta = np.linalg.solve(gram+damping*np.diag(np.diag(gram)+1.e-8), -h@r)
        candidate = p+delta
        if (np.min(candidate[:3]) <= 0. or np.min(candidate[6::3]) <= .05 or
                np.min(candidate[7::3]) <= 0. or np.max(candidate[7::3]) >= np.pi*.5):
            damping *= 8
            continue
        trial = bare(candidate, xy)
        if loss(trial) < loss(r):
            p, r = candidate, trial
            damping = max(1.e-10, damping*.25)
            if np.max(np.abs(delta)/np.maximum(np.abs(p),1.)) < 1.e-8:
                break
        else:
            if np.max(abs(delta)) < 1.e-9:
                break
            damping *= 8.
    err = np.sqrt(np.mean(r*r))*focal
    require(np.isfinite(p).all() and np.all(p[:3]>0.) and err<1., 'left_geometry')
    # Singular cases must not be rescued by the damping term.
    require(np.linalg.cond(jac) < 1.e5, 'unobservable')
    z = points(p)[:,0,1,2]
    return Shape(p, float(err), float(z.max()/z.min()-1))


def observations(shape, uv, principal, focal):
    """Infer H/Z at each sampled native pixel by ray/plane intersection."""
    p = shape.params
    ray = (np.asarray(uv, float)-principal)/focal
    require(ray.ndim==4 and ray.shape[:2]==(3,2) and ray.shape[3]==2, 'bad_pixels')
    ray = np.concatenate([ray, np.ones(ray.shape[:-1]+(1,))], -1)
    right, down, along = basis(p)
    g = points(p)
    # Two measured walls. First horizontal segment goes from fold to left.
    wall = g[:,0,(0,2)]-g[:,0,1,None,:]
    base = g[:,0,1,None,:]
    normal = np.cross(wall,down)
    h_over_z = np.sum(normal[:,:,None,:]*ray,-1)/np.sum(normal*base,-1)[:,:,None]
    require(np.all(h_over_z>0.),'bad_intersection')
    delta = ray/h_over_z[:,:,:,None]-base[:,:,None,:]
    t = np.sum(delta*wall[:,:,None,:],-1)/np.sum(wall*wall,-1)[:,:,None]
    up = -(delta@down)
    valid = (t>.04)&(t<.96)&(up>.04)&(up<.96)
    return h_over_z, valid


def metric(shape, ratio, allowed, q, focal, baseline, *, offset,
           frame_bias=None, omit=None):
    require(q.ndim==4 and q.shape[:2]==(3,8) and q.shape[2:]==ratio.shape[1:]
            and q.dtype.kind in 'iu' and np.max(q)<96*64 and np.min(q)>=0, 'bad_codes')
    # Prevent large near faces from outvoting distant visits. Every fresh
    # exposure first owns the same weight across accepted sample sites.
    x = np.broadcast_to(ratio[:,None],q.shape).reshape(24,-1)
    use = ((q>0)&allowed[:,None]).reshape(24,-1)
    require(np.min(use.sum(-1))>=12, 'not_enough_native')
    d = q.reshape(24,-1).astype(float)/64.
    mass = use/use.sum(1,keepdims=True)
    if frame_bias is not None:
        require(frame_bias.shape==(3,8) and np.isfinite(frame_bias).all(), 'invalid_drift')
        d -= frame_bias.reshape(24,1)
    if omit is not None:
        require(0<=omit<8,'invalid_omit')
        mass[omit::8] = 0.
        use[omit::8] = False
    a = np.median(d[use]/x[use])
    b = 0.
    for _ in range(12):
        w = mass/(1.+((d-a*x-b)/.30)**2)
        mx = (w*x).sum()/w.sum()
        spread = np.sqrt((w*(x-mx)**2).sum()/w.sum())/mx
        if offset:
            require(spread>1.e-6,'no_parallax')
            md = (w*d).sum()/w.sum()
            a = (w*(x-mx)*(d-md)).sum()/(w*(x-mx)**2).sum()
            b = md-a*mx
        else:
            a = (w*x*d).sum()/(w*x*x).sum()
    require(a>0. and np.isfinite([a,b]).all(), 'nonphysical_scale')
    height = focal*baseline/a
    dims = np.r_[shape.params[:2]*height,height]
    dims[:2] = sorted(dims[:2],reverse=True)
    g = points(shape.params)
    centers = .5*(g[:,0,0]+g[:,1,2])*height-np.array([.5*baseline,0.,0.])
    return Result(dims,centers,float(b),float(spread))
