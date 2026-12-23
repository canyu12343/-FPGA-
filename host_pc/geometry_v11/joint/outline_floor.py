"""Experimental stereo support-function fit for a fixed, empty-referenced rig.

The six unknowns are translation on the floor, heading and three lengths.
There is no box class, learned shape, operator ROI, nominal dimension or
range. Both silhouettes must project correctly, and the proposed shape
must explain independent raw Q6 observations. An invalid dimension is never
replaced by a default. This module is not a live measurement source.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from scipy.optimize import least_squares
from .. import burst, panels, measure
from ..panels import need
from ..optics import native, support
from ..field_lab import background


@dataclass(frozen=True)
class Region:
    contour: np.ndarray
    mask: np.ndarray
    pixels: int
    extent: np.ndarray
    xy: np.ndarray
    size: np.ndarray


def components(image, light, valid):
    base, _, _, sigma = light
    changed = (valid & (abs(image-base) > max(12., 4.*sigma))).astype("u1")
    closed = cv2.morphologyEx(changed, cv2.MORPH_CLOSE, np.ones((3, 3), "u1"))
    contours = cv2.findContours(closed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
    found = []
    for c in sorted(contours, key=cv2.contourArea, reverse=True)[:8]:
        pixels = cv2.contourArea(c)
        if pixels < 100:
            break
        x, y, w, h = cv2.boundingRect(c)
        if min(w, h) < 9:
            continue
        mask = cv2.drawContours(np.zeros_like(changed), [c], 0, 1, -1)
        if (pixels < .63*cv2.contourArea(cv2.convexHull(c)) or
                np.mean(changed[mask>0]) < .40):
            continue
        guard = cv2.dilate(mask, np.ones((9,9), "u1"))
        if (guard & ~valid).any() or min(x, y, image.shape[1]-x-w, image.shape[0]-y-h)<6:
            continue
        extent = np.array([x, y, x+w-1, y+h-1])
        eroded = cv2.erode(mask, np.ones((5, 5), "u1"))
        found.append(Region(c.reshape(-1, 2), eroded>0, int(pixels), extent,
                            extent.reshape(2, 2).mean(0), np.array([w,h])))
    return found


def observed(left, grid, chart, noise):
    q, stable = grid
    y, x = np.nonzero(left.mask & stable)
    if len(x)<24:
        return
    uv = np.column_stack((x, y))
    rays = panels.rays(uv, chart.cam)
    m = q[y,x]/64.-chart.cam["d_cx"]
    gap = m + (rays @ chart.n)*chart.B*chart.F/chart.h
    elevated = (m>0.) & (gap>max(.10, 2.*noise))
    if elevated.sum()<16 or elevated.mean()<.20:
        return
    center = np.median(m[elevated])
    # Reject ink on a support or two unrelated objects. Every retained
    # range is a measured value, not a depth synthesized from the mask.
    keep = (m>.55*center) & (m<1.65*center) & (gap>-.2)
    if keep.mean()<.50 or keep.sum()<24:
        return
    ids = np.flatnonzero(keep)
    pick = ids[np.linspace(0, len(ids)-1, min(128,len(ids)), dtype=int)]
    return rays[pick], m[pick], float(center), int(elevated.sum())


def select(chart, ev, scene, noise):
    left, right = [components(im, light, scene.valid)
                   for im, light in zip(ev.eyes, scene.lights, strict=True)]
    need(left and right, "no_separate_outline")
    opts = []
    for a in left:
        depth = observed(a, ev.observed, chart, noise)
        if depth is None:
            continue
        rays, d, center, count = depth
        for b in right:
            off = a.xy-b.xy-[center+chart.cam["d_cx"],0.]
            scale = np.minimum(a.size,b.size)
            if (np.any(abs(off)>2.5+.08*scale) or np.any(abs(a.size-b.size)>4.+.15*scale)
                    or abs(np.log(a.pixels/b.pixels)) > .28):
                continue
            merit = count/(1.+np.linalg.norm(off/scale))
            opts.append((merit, (a,b), rays, d))
    need(opts,"unpaired_or_on_floor")
    opts.sort(key=lambda v:-v[0])
    need(len(opts)==1 or opts[1][0]<.5*opts[0][0], "multiple_objects")
    return opts[0][1:]


BASIS = np.column_stack([(np.arange(8)&k)>0 for k in (1, 2, 4)]).astype(float)-[0.,.5,.5]
THETA = np.arange(64)*(np.pi/32.)
DIRECTIONS = np.stack([np.cos(THETA),np.sin(THETA)])


class Fit:
    def __init__(self, chart, pair, rays, measured):
        self.cam, self.chart = chart.cam, chart
        self.rays, self.q = rays, measured
        self.fb = chart.F*chart.B
        self.dim = np.asarray([self.cam["fx"],self.cam["fy"]])
        self.offset = np.asarray([self.cam["cx"],self.cam["cy"]])
        self.shift = np.array([self.cam["d_cx"],0])
        self.left = pair[0]
        self.goal = np.array([(a.contour@DIRECTIONS).max(0) for a in pair])
        self.sigma = .075+.0015*np.median(measured)
        xyz = self.rays*(self.fb/self.q)[:,None]
        self.z = float(np.median(xyz@chart.t))
        self.x = (self.left.xy[0]-self.offset[0])*np.median(xyz[:,2])/chart.F
        scale = np.median(xyz[:,2])/chart.F
        size = self.left.size*scale
        self.s = max(size[0], size[1])
        self.height = np.clip(np.percentile(xyz@chart.n+chart.h, 85.), size[1]*.15, size[1]*1.2)
        self.width = size[0]
        need(self.z>0. and self.s>0., "invalid_spatial_extent")

    def shape(self, p):
        x, t, yaw = p[:3]
        l, w, h = self.s*np.exp(p[3:])
        center = (self.x+x*self.s)*self.chart.u+(self.z+t*self.s)*self.chart.t-self.chart.h*self.chart.n
        c, s = np.cos(yaw), np.sin(yaw)
        axes = np.array([self.chart.n, self.chart.u*c-self.chart.t*s, self.chart.u*s+self.chart.t*c])
        corner = center+(BASIS*[h,l,w])@axes
        return corner, axes, np.array([l,w,h])

    def silhouette(self, corner):
        z = np.maximum(corner[:,2], 1.)
        left = self.dim*corner[:,:2]/z[:,None]+self.offset
        right = left-self.shift
        right[:,0] -= self.fb/z
        return np.array([left,right])

    def residual(self, corner, axes):
        # For every visible entry plane, inv(Z) = n.ray/(n.point).
        # The last entry into the convex solid sets the frontmost hit.
        v = corner@axes.T
        lo, hi = v.min(0), v.max(0)
        offset = np.where(lo>0., lo, np.where(hi<0., hi, 0.))
        use = offset!=0.
        if not use.any():
            return np.full_like(self.q, 1000.)
        slope = axes[use]/offset[use,None]
        return (self.rays@slope.T).min(1)*self.fb-self.q

    def first(self,p):
        corner,axes,_ = self.shape(p)
        pred = (self.silhouette(corner)@DIRECTIONS).max(1)
        err = self.residual(corner, axes)
        return np.concatenate(((pred-self.goal).ravel(), .65*err/self.sigma))

    def initial(self):
        lower = [-.85, max(-1., -.85*self.z/self.s), -.15, -3.9,-3.9,-3.9]
        upper = [.85,1.,np.pi*.5+.15,.66,.66,.66]
        fits = []
        for angle in (9.,33.,57.,81.):
            ratios = np.array([.75,.55] if angle<45 else [.55,.75])*self.width
            start = [0., .12, np.deg2rad(angle), *np.log(np.clip(
                [ratios[0]/self.s, ratios[1]/self.s, self.height/self.s], .04, 1.6))]
            fit = least_squares(self.first, start, bounds=(lower,upper), loss="soft_l1",
                                max_nfev=45, ftol=1.e-6)
            if fit.success and not fit.active_mask.any():
                fits.append(fit)
        need(fits, "no_closed_hull")
        fits.sort(key=lambda a:a.cost)
        return fits

    def polish(self, p, images, lights):
        # Bind optical transitions to the current convex silhouette. Recheck
        # the hull after every update. Interior artwork is not a silhouette.
        for _ in range(3):
            corner = self.shape(p)[0]
            views = self.silhouette(corner)
            samples = []
            for eye, poly in enumerate(views):
                ii = cv2.convexHull(poly.astype("f"), returnPoints=False).ravel()
                for a,b in zip(ii,np.roll(ii,-1),strict=True):
                    width = np.linalg.norm(poly[b]-poly[a])
                    if width<4.:
                        continue
                    uv = crossings(images[eye], lights[eye], poly[a], poly[b])
                    if len(uv)>=3:
                        samples.append((eye, a, b, uv))
            need(all(sum(k==i for k,_,_,_ in samples)>=5 for i in (0,1)), "missing_stereo_outline")

            def edges(x):
                c,ax,_ = self.shape(x)
                projected = self.silhouette(c)
                rows = []
                for e,a,b,uv in samples:
                    p0 = projected[e,a]
                    d = projected[e,b]-p0
                    n = np.array([d[1],-d[0]])/max(np.hypot(*d), 1.e-4)
                    rows.append((uv-p0)@n)
                rows.append(self.residual(c,ax)*.20/self.sigma)
                rows.append(((projected@DIRECTIONS).max(1)-self.goal).ravel()*.06)
                return np.concatenate(rows)
            slack = np.array([.07,.07,.18,.18,.18,.18])
            adj = least_squares(edges, p, loss="soft_l1", f_scale=.26, max_nfev=30,
                                bounds=(p-slack,p+slack), ftol=1.e-6)
            need(adj.success, "outline_opt_failed")
            p = adj.x
            nlines = len(samples)
            data = np.abs(edges(p)[:sum(len(s[-1]) for s in samples)])
        return p, dict(arcs=nlines, points=len(data), median_edge=float(np.median(data)),
                       p90_edge=float(np.percentile(data,90)))

    def check(self, p):
        corner, axes, lengths = self.shape(p)
        projected = self.silhouette(corner)
        delta = np.abs((projected@DIRECTIONS).max(1)-self.goal)
        residual = abs(self.residual(corner, axes))
        need(np.percentile(delta,90.) < 2.6, "outer_contour_conflict")
        need(np.median(residual)<2.*self.sigma and np.mean(residual<3.*self.sigma)>.65, "q6_shape_conflict")
        hull = cv2.convexHull(projected[0].astype("f"))
        support = cv2.fillConvexPoly(np.zeros_like(self.left.mask, dtype="u1"),
                                     np.rint(hull).astype("i4"),1)
        need(support[self.left.mask].mean()>.90 and
             self.left.pixels>.75*np.count_nonzero(support), "exterior_conflict")
        shape = measure.geometry(lengths, corner, self.cam)
        return dict(dims=shape["dims"], xyz=shape["xyz"], note=dict(
            contour_p90=float(np.percentile(delta,90.)), q_med=float(np.median(residual)),
            q_p90=float(np.percentile(residual,90.)), count=len(self.q)))


def crossings(im, light, a, b):
    base, _, _, sigma = light
    d = b-a
    length = np.linalg.norm(d)
    # Outward normal for the CCW cv2 hull in image coordinates.
    normal = np.array([d[1],-d[0]])/length
    k = int(np.argmax(abs(normal)))
    v = 1-k
    offset = np.arange(-4.,5.)
    u = np.arange(np.ceil(min(a[v],b[v])+.09*abs(d[v])),
                  np.floor(max(a[v],b[v])-.09*abs(d[v]))+1.)
    if len(u)>30:
        u = u[np.linspace(0,len(u)-1,30,dtype=int)]
    pred = a[k]+(u-a[v])*d[k]/d[v]
    sign = np.sign(normal[k])
    col = np.rint(pred)[:,None]+sign*offset
    xy = [col, np.broadcast_to(u[:,None],col.shape)][::1 if k==0 else -1]
    x,y = (r.astype(int) for r in xy)
    if not (len(x) and np.min(x)>=0 and np.min(y)>=0 and np.max(x)<im.shape[1] and np.max(y)<im.shape[0]):
        return np.zeros((0,2))
    current, empty = im[y,x].astype(float), base[y,x].astype(float)
    inside = np.median(current[:,:3],1)[:,None]
    contrast = inside-empty
    difference = current-empty
    significant = abs(contrast)>max(13.,5.*sigma)
    alpha = difference/np.where(significant,contrast,1.)
    # A short integration of foreground fractions estimates the intercept.
    # It never evaluates range and never blends disparity values.
    frac = np.clip(alpha[:,2:7],0.,1.)
    edge = col[:,4]+sign*(frac.sum(1)-2.5)
    valid = (significant[:,2:7].all(1) &
             (np.max(abs(difference[:,-2:]),1)<max(10.,5.*sigma)) &
             (np.min(contrast[:,2:7],1)*np.max(contrast[:,2:7],1)>0.) &
             (frac[:,0]>.6) & (frac[:,-1]<.4) & (np.max(np.diff(frac,axis=1),1)<.47) &
             (abs(edge-pred)<2.1))
    return np.column_stack((edge,u))[valid,::1 if k==0 else -1]


def experiment(raw, cam, references):
    """Return two research hypotheses and diagnostics; no deployment route."""
    ev = native.Evidence(raw)
    motion = burst.check([(f["raw_left"].copy(), f["raw_right"].copy()) for f in raw])
    chart, info = support.fit(ev, cam, motion)
    old = background.best_reference(references, ev.eyes, chart, info)
    pair, rays, measured = select(chart, ev, old, info["sigma_px"])
    solver = Fit(chart, pair, rays, measured)
    first = solver.initial()
    best = first[0].x
    out = dict(score=float(first[0].cost), proposals=len(first), width=int(pair[0].size[0]))
    for k in ("coarse", "refined"):
        try:
            if k=="refined":
                p, detail = solver.polish(best, ev.eyes, old.lights)
                out["edge"] = detail
            else:
                p = best
            out[k] = solver.check(p)
        except measure.NUMERIC as exc:
            out[k] = dict(reason=str(exc)[:72])
    return out
