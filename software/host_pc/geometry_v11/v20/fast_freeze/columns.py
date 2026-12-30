"""Gather fixed observations once per three-stop finite-difference solve.

No history or images are read here.  A geometry row sees all four shared
coordinates and exactly three coordinates of its own stop.  Transfer rows
continue to see all thirteen coordinates through the translation contrasts.
"""
import numpy as np

from ...joint import lines
from ...panels import need
from .. import faceprint, translation
from ..differential import stencil
from ..faceprint import ties


class Images:
    """Seven perturbations per visit in a common array, in original row order."""

    def __init__(self, visits, cam):
        self.cam = cam
        self.fb = cam["fx"] * cam["baseline_mm"]
        self.blocks = []
        self.views = np.arange(3)
        all_planes, all_edges = [], []
        pos = 0
        for j, visit in enumerate(visits):
            begin = pos
            for plane in visit.constraints:
                end = pos + len(plane.observed)
                all_planes.append((j, plane, np.arange(pos, end)))
                pos = end
            edge = visit.contour
            if edge is not None:
                end = pos + 2 * len(edge.edges)
                all_edges.append((j, edge, np.arange(pos, end).reshape(2, -1)))
                pos = end
            need(pos > begin, "unobserved_visit")
            local = 4 + 3 * j
            self.blocks.append(([0, 1, 2, 3, local, local + 1, local + 2], slice(begin, pos)))
        self.cols = np.array([b[0] for b in self.blocks]).T
        self.size = pos
        self.has_planes = bool(all_planes)
        self.has_edges = bool(all_edges)
        if all_planes:
            self.view = np.array([v for v, _, _ in all_planes])
            self.axis = np.array([lines.BITS[p.axis] for _, p, _ in all_planes])
            self.start = np.array([p.start for _, p, _ in all_planes])
            self.rays = tuple(p.rays for _, p, _ in all_planes)
            self.plane_rows = np.concatenate([i for _, _, i in all_planes])
            self.by_ray = np.repeat(np.arange(len(all_planes)), [len(t) for t in self.rays])
            self.mass = np.concatenate([p.mass for _, p, _ in all_planes])
            self.observed = np.concatenate([p.observed for _, p, _ in all_planes])
        if all_edges:
            self.eye_rows = np.concatenate([i for _, _, i in all_edges], axis=1)
            self.edge_view = np.concatenate([np.full(len(e.edges), v) for v, e, _ in all_edges])
            self.a, self.b = np.concatenate([e.edges for _, e, _ in all_edges]).T
            self.target = np.concatenate([e.target for _, e, _ in all_edges], axis=1)
            self.scale = np.concatenate([e.spread for _, e, _ in all_edges]) * np.sqrt(7.)
            self.contact = np.flatnonzero(((self.a | self.b) & 1) == 0)

    def apply(self, xyz):
        # xyz: perturbation, visit, corner, coordinate.  The base has length 1.
        out = np.empty((len(xyz), self.size))
        if self.has_planes:
            n = xyz[:, self.view, self.axis] - xyz[:, self.view, 0]
            at = xyz[:, self.view, self.start]
            denominator = (n[..., None, :] @ at[..., None])[..., 0, 0]
            need((abs(denominator) > .01).all(), "grazing_plane")
            # Each ray batch still multiplies a *single* three-vector.
            # Switching to a 3x7 matrix changes rounding in the Jacobian.
            measured = np.concatenate(
                [(r @ n[:, i, :, None])[..., 0] for i, r in enumerate(self.rays)], axis=1
            )
            e = self.fb * measured / denominator[:, self.by_ray] - self.observed
            out[:, self.plane_rows] = self.mass * e / np.hypot(.12, e * .4)
        if self.has_edges:
            uv = lines.projection(xyz, self.cam)
            origin = uv[:, :, self.edge_view, self.a]
            step = uv[:, :, self.edge_view, self.b] - origin
            diff = self.target[:, None] - origin
            e = (step[..., 0] * diff[..., 1] - step[..., 1] * diff[..., 0]) / np.maximum(
                lines.EPS, np.hypot(step[..., 0], step[..., 1]))
            k = self.contact
            if len(k):
                inside = uv.mean(3)[:, :, self.edge_view[k]] - origin[:, :, k]
                walk = step[:, :, k]
                sign = walk[..., 0] * inside[..., 1] - walk[..., 1] * inside[..., 0]
                bottom = e[:, :, k]
                e[:, :, k] = np.where(bottom * sign > 0., bottom, 0.)
            robust = np.sqrt(2. / (np.hypot(1., e / .75) + 1.))
            out[:, self.eye_rows] = (e * robust / self.scale).transpose(1, 0, 2)
        return out


class Links(stencil.Transfers):
    """Share calibration, not matches. Keep each pair's exact rectangular size."""

    def __init__(self, network):
        super().__init__(network)
        self.source = np.array([(t.source, t.dest) for t in network.pairs])
        self.dest = self.source[:, ::-1]
        self.points, targets = [], []
        start = 0
        for t in network.pairs:
            end = start + len(t.p)
            self.points.append((np.stack((t.p, t.q)), slice(start, end)))
            targets.append(np.column_stack((t.q[:, :2], t.p[:, :2])))
            start = end
        self.target = np.concatenate(targets)
        self.work = np.empty((13, 2, start, 3))

    def errors(self, states, centers, tangent):
        floor = self.network.floor
        delta = translation.C.T @ centers @ tangent.T
        offsets = translation.C @ delta @ floor.plane
        local = centers.mean(1)[:, None] + offsets
        # The base residual rechecks the common half-plane like Network.errors.
        # The thirteen differential probes share the stencil's original basis.
        x, y, sign = ties.normaliser(floor.layout) if len(states) == 1 else self.basis
        angle = (states[:, 6::3] * sign)[:, :, None]
        co, si = np.cos(angle), np.sin(angle)
        pair = np.stack((co * x + si * y, co * y - si * x), axis=1)
        k, j = self.n, self.i
        p = local[:, j] + self.side[None, :, None] * pair[:, k, j] * states[:, k, None] / 2
        orient = np.stack([pair[:, 1 - k, j], np.broadcast_to(-floor.layout.vertical, p.shape), p], axis=-1)
        mat = self.focal[:, :, :3] @ orient
        mat[:, :, :, 2] += self.focal[:, :, 3]
        inv = np.linalg.inv(mat)
        # Work in both directions.  No padding or multiplication of unrelated
        # points, and the point-major [forward xy, backward xy] order is fixed.
        transforms = (mat[:, self.dest] @ inv[:, self.source]).swapaxes(-1, -2)
        rays = self.work[:len(states)]
        for i, (a, section) in enumerate(self.points):
            np.matmul(a, transforms[:, i], out=rays[:, :, section])
        need((abs(rays[..., 2]) > 1.e-9).all(), "ray_at_infinity")
        d = np.empty((len(states), len(self.target), 4))
        for i in range(4):
            ray = rays[:, i // 2]
            np.divide(ray[..., i % 2], ray[..., 2], out=d[..., i])
        d -= self.target
        e = d.reshape(len(states), -1)
        scale = e / .35
        np.hypot(1., scale, out=scale)
        scale += 1.
        np.divide(2., scale, out=scale)
        np.sqrt(scale, out=scale)
        e *= self.weights
        e *= scale
        return e


class Columns:
    """Same two-point steps and optimizer row order as differential.stencil."""

    def __init__(self, layout, visits, cam, network):
        need(len(visits) == 3, "three_static_visits_required")
        self.layout = layout
        self.sigma = max(.85, .004 * layout.above)
        if network is not None:
            faceprint.informative(network)
        self.images = Images(visits, cam)
        self.links = Links(network) if network is not None else None
        self.last = None

    def residual(self, p):
        xyz = self.layout.vertices(p)
        rows = [np.array([(p[3] - self.layout.above) / self.sigma]), self.images.apply(xyz[None])[0]]
        if self.links is not None:
            centers = self.layout.centers(p)
            need(len(centers) == 3, "three_print_views_required")
            rows.append(self.links.errors(p[None], centers[None], self.layout.tangent)[0])
        value = np.concatenate(rows)
        self.last = (p.tobytes(), value.copy())
        return value

    def jacobian(self, p):
        probes, dx = stencil.samples(p)
        value = (self.last[1] if self.last is not None and p.tobytes() == self.last[0]
                 else self.residual(p))
        xyz, centers = stencil.vertices(self.layout, probes)
        out = np.zeros((13, len(value)))
        out[:, 0] = (probes[:, 3] - self.layout.above) / self.sigma - value[0]
        images = self.images
        end = 1 + images.size
        change = images.apply(xyz[images.cols, images.views]) - value[1:end]
        for cols, part in images.blocks:
            out[cols, 1 + part.start:1 + part.stop] = change[:, part]
        if self.links is not None:
            r = self.links.errors(probes, centers, self.layout.tangent)
            out[:, end:] = r - value[end:]
            end += r.shape[1]
        need(end == len(value), "wrong_residual_size")
        out /= dx[:, None]
        return out.T
