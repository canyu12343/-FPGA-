"""Stereo cuboid adjustment. Metric scale is constrained by native interior rays."""
from dataclasses import dataclass
import cv2
import numpy as np
from scipy.optimize import least_squares
from . import lines
from .. import panels, measure
from ..panels import need


@dataclass
class Interior:
    index: np.ndarray
    ray: np.ndarray
    code: np.ndarray
    inverse_sigma: np.ndarray
    counts: tuple

    def error(self, vertices, cam):
        normals, _ = lines.basis(vertices)
        location = np.einsum("ij,ij->i", normals, vertices[self.index])
        observed = np.asarray(self.counts) > 0
        need(np.all(np.abs(location[observed]) > .25), "edge_on_plane")
        planes = normals*(cam["fx"]*cam["baseline_mm"]/np.where(observed, location, 1.)[:, None])
        return np.einsum("ij,ij->i", planes[self.ray[:, 3].astype(int)], self.ray[:, :3])-self.code


def quantized_observations(cam, vertices, q, valid):
    """Select at most one measured Q6 sample per occupied 7x7 tile per visible plane."""
    fb = cam["fx"]*cam["baseline_mm"]
    normals, _ = lines.basis(vertices)
    front = lines.facing(vertices, cam)
    indices = np.where(front[1], lines.BITS, 0)
    xy = panels.project(vertices, cam)
    samples = []
    counts = np.zeros(3, int)
    for k, b in enumerate(lines.BITS):
        if not front[:, k].any():
            continue
        p = indices[k]
        s, t = lines.BITS[lines.BITS != b]
        quad = xy[p+np.array([0, s, s+t, t])]
        x0, y0 = np.maximum(0, np.floor(quad.min(0)).astype(int)-2)
        x1, y1 = np.minimum(q.shape[::-1], np.ceil(quad.max(0)).astype(int)+3)
        if min(x1-x0, y1-y0) < 12:
            continue
        window = np.zeros((y1-y0,x1-x0), "u1")
        cv2.fillConvexPoly(window, np.rint((quad-[x0,y0])*32).astype("i"), 1, shift=5)
        margin = cv2.distanceTransform(window, cv2.DIST_L2, 5)
        if margin.max() <= 5.5:
            continue
        y, x = np.nonzero((margin >= min(9., max(5., .56*margin.max()))) & valid[y0:y1, x0:x1])
        x, y = x+x0, y+y0
        if len(x) < 16:
            continue
        orient = normals[k]
        dist = orient@vertices[p]
        if abs(dist) < 1.:
            continue
        ray = panels.rays(np.c_[x,y], cam)
        measured = q[y,x].astype(np.float64)/64.-cam["d_cx"]
        plane = fb*orient/dist
        residual = measured-ray@plane
        good = (abs(residual) < 1.) & (measured > 0.)
        if good.sum() < max(16, .42*len(x)):
            continue
        # Median over residual, not raw depth, so a sloping side is not flattened.
        sigma = np.clip(1.4826*np.median(abs(residual[good]-np.median(residual[good]))), .08, .45)
        key = (y//7)*((q.shape[1]+6)//7)+x//7
        order = np.lexsort((residual, key))
        order = order[good[order]]
        _, start, length = np.unique(key[order], return_index=True, return_counts=True)
        subset = order[start[length >= 3]+length[length >= 3]//2]
        if len(subset) < 3:
            continue
        counts[k] = len(subset)
        # Repeated census windows are correlated. Cap independent information
        # even on a large, rich-texture plane. Downweight glancing incidence.
        incidence = np.median(abs(ray[subset]@orient))
        weight = np.sqrt(min(1., 42./len(subset))*min(1., incidence/.45))
        weight /= np.hypot(.07, sigma*.65)
        samples.append(np.c_[ray[subset], np.full(len(subset), k),
                             measured[subset], np.full(len(subset), weight)])
    need(samples, "unsupported_volume")
    points = np.vstack(samples)
    return Interior(indices, points[:, :4], points[:, 4], points[:, 5], tuple(map(int, counts)))


class Local:
    """Nine degrees of freedom in image-scale units. No shape-size prior."""
    def __init__(self, chart, vertices):
        self.ref = vertices
        self.chart = chart
        self.center = vertices.mean(0)
        self.axes, self.sizes = lines.basis(vertices)
        self.scale = self.center[2]/chart.F
        self.rad = self.scale/np.linalg.norm(self.sizes)
        self.delta = self.center[2]**2/(chart.F*chart.B)
        self.relation = 1. if self.axes[0]@chart.n > 0. else -1.
        self.width = np.linalg.norm(self.sizes)/self.scale

    def model(self, val):
        rot = cv2.Rodrigues(self.rad*val[3:6])[0]
        axes = (self.axes@rot.T)*(self.sizes+self.scale*val[6:])[:, None]
        center = self.center*(1.+self.delta*val[2]/self.center[2])
        center = center+np.array([*val[:2], 0.])*self.scale
        return center+(lines.COEFFICIENTS-.5)@axes

    def prior(self, v, new):
        n = self.chart.n*self.relation
        vec = new[1]-new[0]
        dp = np.dot(new[[0, 2, 4, 6]].mean(0), self.chart.n)+self.chart.h
        # One floor constraint for the whole model, not one constraint per pixel.
        vertical = np.cross(vec/np.linalg.norm(vec), n)/.0087
        return np.r_[vertical, dp/max(3., .007*self.center[2]),
                     v[2]/.22, v[:2]/3., v[3:6]/(.10*self.width), v[6:]/5.]


def adjust(chart, eyes, q, valid, reference, *, depth=True, strength=1., steps=1):
    cam = chart.cam
    start = np.array(reference["corners"], float)
    active = start.copy()
    loc = Local(chart, start)
    p = np.zeros(9)
    lower = -np.r_[6., 6., min(.65, .06*loc.center[2]/loc.delta),
                   np.repeat(.12*loc.width, 3), np.minimum(.14*loc.sizes/loc.scale, 12.)]
    upper = -lower
    need(1 <= steps <= 4, "invalid_iteration_count")
    for turn in range(steps):
        edges = lines.extract(eyes, active, cam, 4. if not turn else 3.)
        pts = quantized_observations(cam, active, q, valid)

        def residual(x):
            vertices = loc.model(x)
            dist = edges.distance(lines.projection(vertices, cam))
            rays = pts.error(vertices, cam)*pts.inverse_sigma*strength
            return np.concatenate([(dist/edges.spread).ravel(),
                                    rays if depth else rays[:0], loc.prior(x, vertices)])

        solution = least_squares(residual, p, bounds=(lower, upper), loss="soft_l1", f_scale=.6,
                                 x_scale="jac", max_nfev=30, ftol=1.e-5, xtol=1.e-5)
        need(solution.success and not solution.active_mask.any(), "not_converged")
        p = solution.x
        active = loc.model(p)
    dims = lines.basis(active)[1]
    item = measure.geometry(dims[[1,2,0]], active, cam)
    optical = edges.distance(lines.projection(active, cam))
    result = dict(lines=int(len(np.unique(edges.edges, axis=0))), tiles=pts.counts,
                  native_before_px=float(np.median(abs(pts.error(start, cam)))),
                  native_after_px=float(np.median(abs(pts.error(active, cam)))),
                  optical_before_px=float(np.median(abs(edges.distance(lines.projection(start, cam))))),
                  optical_after_px=float(np.median(abs(optical))),
                  pixel_shift=float(np.linalg.norm(lines.projection(active, cam)-
                                                    lines.projection(start, cam), axis=-1).max()),
                  correction=p.tolist())
    return item, result
