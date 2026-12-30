"""One immutable hull's repeated mask trials. No cache leaves the installation."""
from copy import copy

import cv2
import numpy as np

from geometry_v11 import measure, panels
from geometry_v11.joint import current, lines
from geometry_v11.panels import need


def _inside(shape, quad, observed, bounded):
    # Preserve the full original fixed-point raster even at a sensor edge.
    patch = np.zeros(shape, "u1")
    cv2.fillConvexPoly(patch, np.rint(quad*32.).astype("i"), 1, shift=5)
    y0, x0 = 0, 0
    region = np.s_[:, :]
    if bounded:
        # Optional second experiment, following search_cost/patch_window.py.
        # Keep a real halo and horizontal IPP alignment. Never invent background.
        x, y, w, h = cv2.boundingRect(patch)
        if not w:
            return None
        y0, x0 = max(0, y-1), max(0, ((x-1)//64)*64)
        region = np.s_[y0:min(y+h+1, shape[0]), x0:min((x+w+64)//64*64, shape[1])]
    margin = cv2.distanceTransform(patch[region], cv2.DIST_L2, 3)
    peak = margin.max()
    if peak < 3.:
        return None
    y, x = np.nonzero((margin >= min(7., max(2., .45*peak))) & observed[region])
    return x+x0, y+y0


class _Footprints:
    """All eligible coordinates, including disagreements and unsupported planes."""
    def __init__(self, cam, vertices, observed, bounded):
        self.cam = cam
        self.fb = cam["fx"]*cam["baseline_mm"]
        self.normal, _ = lines.basis(vertices)
        visible = lines.facing(vertices, cam)
        self.indices = np.where(visible[1], lines.BITS, 0)
        uv = panels.project(vertices, cam)
        self.faces = []
        for k, bit in enumerate(lines.BITS):
            if not visible[:, k].any():
                continue
            a, b = lines.BITS[lines.BITS != bit]
            first = self.indices[k]
            dist = vertices[first]@self.normal[k]
            if abs(dist) < .5:
                continue
            quad = uv[first+np.array([0, a, a+b, b])]
            xy = _inside(observed.shape, quad, observed, bounded)
            if xy is not None:
                self.faces.append((k, dist, *xy))

    def select(self, vertices, family, q, mask=None):
        patch = current.Patches.__new__(current.Patches)
        patch.fb, patch.cx_delta = self.fb, self.cam["d_cx"]
        patch.indices = self.indices
        patch.supported = []
        groups = []
        for k, dist, x, y in self.faces:
            if mask is not None:
                eligible = mask[y, x]
                x, y = x[eligible], y[eligible]
            if len(x) < 12:
                continue
            # Deliberately re-run the original 1-D BLAS reduction on this
            # mask's ordered samples. Do not subset a differently sized GEMV.
            pred = self.fb*(panels.rays(np.c_[x, y], self.cam)@self.normal[k])/dist
            accept = abs(pred+patch.cx_delta-q[y, x]/64.) < .8
            if accept.sum() < max(12., .39*len(x)):
                continue
            take = np.flatnonzero(accept)
            ids = take[np.rint(np.linspace(0, len(take)-1, min(600, len(take)))).astype(int)]
            groups.append(np.c_[x[ids], y[ids], np.full(len(ids), k)])
            patch.supported.append(k)
        if family == "top":
            need(0 in patch.supported and len(patch.supported) >= 2, "no_roof_range")
        else:
            need(1 in patch.supported and 2 in patch.supported, "missing_wall_range")
        patch.x, patch.y, patch.ids = np.vstack(groups).T.astype(int)
        patch.rays = panels.rays(np.c_[patch.x, patch.y], self.cam)
        patch.by_face = [np.flatnonzero(patch.ids == tag) for tag in patch.supported]
        patch.regions = [[chunk for axis in (patch.x, patch.y)
                          for chunk in np.array_split(face[np.argsort(axis[face])], 4)]
                         for face in patch.by_face]
        patch.seed = patch.predict(vertices)
        patch.reference = q[patch.y, patch.x].astype(float)/64.
        return patch


def _coefficients(engine, patch, dx):
    """One unchanged finite-difference pose, including the optical residual."""
    points = engine.model.vertices(dx)
    edge = engine.edges.segments.distance(lines.projection(points, engine.cam)).ravel()
    normals, _ = lines.basis(points)
    distance = np.einsum("ij,ij->i", normals, points[patch.indices])
    need(np.all(abs(distance[patch.supported]) > .25), "unobservable_surface")
    factors = patch.fb/np.where(abs(distance) > .25, distance, 1.)
    return edge, distance, normals*factors[:, None]


def _predict(patch, item):
    _, distance, vectors = item
    # An additional candidate plane can still fail this test even though
    # every original plane passed at the same perturbation.
    need(np.all(abs(distance[patch.supported]) > .25), "unobservable_surface")
    return np.einsum("ij,ij->i", patch.rays, vectors[patch.ids])+patch.cx_delta


class Geometry:
    """Create only within one synchronous install. Retain no image in a Refit."""
    def __init__(self, chart, eyes, q, observed, proposal, *, bounded=False):
        engine = current.Refit.__new__(current.Refit)
        engine.cam = dict(chart.cam)
        engine.family = proposal["method"]
        need(engine.family in ("top", "walls", "facets"), "unsupported_method")
        engine.start = np.asarray(proposal["corners"], float)
        measure.geometry(proposal["dims"], engine.start, chart.cam, proposal["xyz"])
        engine.model = current.Shape(engine.start, chart.cam)
        engine.signature = current.Signature(eyes, engine.start, engine.cam)
        engine.edges = current.Stroke(eyes, engine.start, engine.cam)
        self.original = engine
        self.footprints = _Footprints(chart.cam, engine.start, observed, bounded)
        self.q, self.observed = q, observed
        first = self.footprints.select(engine.start, engine.family, q)
        self.poses = [(_coefficients(engine, first, d), _coefficients(engine, first, -d))
                      for d in np.eye(9)*.01]
        self.optical = np.stack([(a[0]-b[0])/.02 for a, b in self.poses], axis=1)
        self._finish(engine, first)
        engine.reg = np.diag(1./np.array([1., 1., .12, 1.1, 1.1, 1.1, 1.8, 1.8, 1.8])**2)
        engine.nominal = lines.projection(engine.start, engine.cam)

    def _finish(self, engine, patch):
        engine.patch = patch
        depth = np.stack([(_predict(patch, a)-_predict(patch, b))/.02
                          for a, b in self.poses], axis=1)
        engine.jac = np.vstack((self.optical, depth))
        engine.soft = np.r_[np.full(engine.edges.predicted.size, .64), np.full(len(patch.ids), .18)]

    def variant(self, keep):
        if (keep.shape != self.observed.shape or keep.dtype != np.bool_
                or np.any(keep & ~self.observed)):
            raise RuntimeError("join_mask_expansion")
        # Identity matters to paired_probes, including equal address lists.
        engine = copy(self.original)
        patch = self.footprints.select(engine.start, engine.family, self.q, keep)
        self._finish(engine, patch)
        return engine
