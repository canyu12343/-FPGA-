"""Reproject a verified keyframe, then measure this exposure independently.

Only grey-level probes are interpolated. Each Q6 probe is taken from a
distinct integer camera address with the original confidence bits. The
tracked pose cannot waive the two-surface or current-image checks.
"""
from copy import copy
from dataclasses import replace

import cv2
import numpy as np
from udp_contest_v9 import reliable

from .. import measure, panels
from ..joint import bundle, lines
from ..optics import projective as pg
from ..panels import need
from .track_rigid import faces
from .tracked_fit import irls


class Photometry:
    """Dense binocular occlusion test in the coordinates of the original hull."""
    def __init__(self, lock):
        self.change = lock.change
        self.regions = []
        quads = list(faces(lock.engine.start, lock.engine.cam))
        for uv, x, y, _, inside in self.change.bank:
            ids = np.full(inside.shape, 255, "u1")
            for k, quad in enumerate(quads):
                cv2.fillConvexPoly(ids, np.rint((uv[quad]-[x, y])*16.).astype("i"), k, shift=4)
            keep = inside & (ids != 255)
            need(np.count_nonzero(keep) > .98*inside.sum(), "unmapped_track_hull")
            bank = []
            for k, quad in enumerate(quads):
                use = (keep & (ids == k)).astype("u1")
                j, i, w, h = cv2.boundingRect(use)
                if w and h:
                    reg = np.s_[i:i+h, j:j+w]
                    src = (uv[quad]-[x+j, y+i]).astype("f")
                    bank.append((quad, src, reg, (w, h), use[reg].copy()))
            self.regions.append((bank, keep))

    def verify(self, images, q, conf, corners, views):
        peak = 0
        appearance = 0.
        for eye, (image, record, region) in enumerate(zip(
                images, self.change.bank, self.regions, strict=True)):
            anchor = record[3]
            bank, keep = region
            value = np.zeros_like(anchor)
            for quad, source, bounds, size, mask in bank:
                forward = cv2.getPerspectiveTransform(source, views[eye, quad].astype("f"))
                need(abs(np.linalg.det(forward)) > 1.e-7, "track_offscreen")
                grey = cv2.warpPerspective(image, forward, size,
                                           flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
                cv2.copyTo(grey, mask, value[bounds])
            raw = cv2.subtract(value, anchor, dtype=cv2.CV_16S)
            offset = int(np.median(raw[::3, ::3][keep[::3, ::3]]))
            error = abs(raw-offset)
            peak = max(peak, self.change.patch((error > 28) & keep))
            need(peak < 32, "local_occlusion")
            subset = error[keep]
            appearance = max(appearance, float(np.mean(np.minimum(25, subset))))
            need(abs(offset) <= 32 and np.mean(subset > 22) <= .065 and
                 appearance < 6., "changed_surface")
            if eye == 0:
                # Check a real closer occluder even if its brightness matches.
                # Scan the current projected hull, not a resampled depth map.
                poly = cv2.convexHull(views[0].astype("f"))
                x, y, w, h = cv2.boundingRect(poly)
                crop = np.s_[y:y+h, x:x+w]
                use = np.zeros((h, w), "u1")
                cv2.fillConvexPoly(use, np.rint((poly-[x, y])*16).astype("i"), 1, shift=4)
                use = cv2.erode(use, np.ones((5, 5), "u1"), borderValue=0)
                code, quality = q[crop], conf[crop]
                cam = self.change.cam
                near = cam["baseline_mm"]*cam["fx"]/corners[:, 2].min()+cam["d_cx"]
                mask = ((code > (near+1.)*64.) & reliable(code, quality) &
                        ((quality & 192) == 192) & (use != 0))
                need(self.change.patch(mask) < 24, "nearer_occlusion")
        return peak, appearance


def fold_evidence(x, y, face, prediction, observed, usable):
    """Reject flat impostors using disjoint, face-balanced disparity witnesses.

    Two fits predict held-out current rays. The null model has one unrestricted
    affine disparity plane. The alternative adds one scalar multiplying the
    non-planar component predicted by the *independent optical proposal*.
    """
    ids = np.flatnonzero(usable)
    tags = face[ids]
    groups = [np.flatnonzero(tags == tag) for tag in np.unique(tags)]
    need(len(groups) >= 2 and min(map(len, groups)) >= 8, "weak_track_faces")
    plane = np.column_stack([x[ids], y[ids], np.ones(len(ids))])
    plane[:, :2] -= plane[:, :2].mean(0)
    measured = observed[ids]
    template = prediction[ids]
    both = np.column_stack([measured, template])
    results = []
    for flip in (0, 1):
        train = np.concatenate([g[flip::2] for g in groups])
        held = np.concatenate([g[1-flip::2] for g in groups])
        count = np.bincount(tags[train])
        weight = 1./count[tags[train]]
        at = plane[train].T*weight
        linear = np.linalg.solve(at@plane[train], at@both[train])
        residual, bend = (both-plane@linear).T
        power = np.sum(weight*bend[train]**2)
        need(power > len(groups)*(2./64.)**2, "shallow_track_fold")
        ratio = np.dot(weight*bend[train], residual[train])/power
        need(.5 < ratio < 1.5, "flat_track_depth")
        a = abs(residual[held])
        b = abs(residual[held]-ratio*bend[held])
        w = 1./np.bincount(tags[held])[tags[held]]
        gain = float(w@(np.minimum(.6, a)-np.minimum(.6, b))/len(groups))
        need(gain > 2./64., "unresolved_track_fold")
        results.append(gain)
    return min(results)


def witness_fold(surf, seed, counts, q, confidence):
    """Use all trusted samples of the supported faces, including outliers.

    The pose fit may assign zero weight to pixels disagreeing with its depth.
    Excluding those pixels from the independent flat-wall veto would bias
    this test towards the proposed cuboid.
    """
    code, quality = q[surf.y, surf.x], confidence[surf.y, surf.x]
    observed = code.astype(float)/64.
    valid = reliable(code, quality) & ((quality & 192) == 192)
    included = np.zeros(len(valid), bool)
    for ids, count in zip(surf.by_face, counts, strict=True):
        if count:
            included[ids] = True
    return observed, fold_evidence(surf.x, surf.y, surf.ids, seed, observed, valid & included)


def local_fold(engine, data, evidence):
    """Check the same non-planarity for a small, directly measured shift."""
    dx, dy = evidence["registration_px"]
    surf = copy(engine.patch)
    surf.x, surf.y = surf.x+dx, surf.y+dy
    surf.rays = panels.rays(np.column_stack([surf.x, surf.y]), engine.cam)
    corners = engine.start+engine.model.scale*np.array([dx, dy, 0.])
    seed = surf.predict(corners)
    return witness_fold(surf, seed, evidence["measured"], data[2], data[3])[1]


class Measure:
    """Remeasure all nine pose and extent degrees after a rigid optical proposal."""
    def __init__(self, lock):
        self.lock = lock
        self.engine = e = lock.engine
        self.camera = e.cam
        self.photo = Photometry(lock)
        a, b = e.edges.segments.edges.T
        p, q = e.nominal[:, a], e.nominal[:, b]
        t = ((e.edges.segments.target-p)*(q-p)).sum(2)/((q-p)**2).sum(2)
        za, zb = e.start[a, 2], e.start[b, 2]
        self.ab = a, b
        self.fraction = t*za/((1.-t)*zb+t*za)
        depth = e.patch.fb/(e.patch.seed-e.patch.cx_delta)
        self.local = (e.patch.rays*depth[:, None]-e.model.center)@e.model.axis.T
        self.layout = None

    def strokes(self, points, view):
        edge = copy(self.engine.edges)
        a, b = self.ab
        delta = view[:, b]-view[:, a]
        length = np.linalg.norm(delta, axis=2)
        need(length.min() > 6., "grazing_track_lines")
        edge.normal = delta[..., [1, 0]]*[-1., 1.]/length[..., None]
        t = self.fraction
        f = t*points[b, 2]/((1.-t)*points[a, 2]+t*points[b, 2])
        target = view[:, a]+f[..., None]*delta+edge.predicted[..., None]*edge.normal
        coords = target[:, :, None, :]+edge.t[:, None]*edge.normal[:, :, None, :]
        edge.maps = [(uv[..., 0].astype("f"), uv[..., 1].astype("f")) for uv in coords]
        edge.segments = replace(edge.segments, target=target)
        return edge

    def interior(self, pose, shape):
        s = copy(self.engine.patch)
        mapped = panels.project(pose.center+self.local@pose.axes, self.camera)
        s.x, s.y = np.rint(mapped).astype(int).T
        need(s.x.min() >= 0 and s.y.min() >= 0 and s.x.max() < shape[1] and
             s.y.max() < shape[0], "track_sample_outside")
        # A projected face that shrinks may collapse adjacent probe addresses.
        # Do not let one actual Q6 pixel vote twice, even across faces.
        addr = s.y*shape[1]+s.x
        keep = np.zeros(len(addr), bool)
        keep[np.unique(addr, return_index=True)[1]] = True
        if not keep.all():
            groups = [f[keep[f]] for f in s.by_face]
            need(all(len(g) >= max(8, .75*len(f)) for g, f in zip(groups, s.by_face)),
                 "track_probe_collapse")
            s.by_face = groups
            s.regions = [[g[keep[g]] for g in groups] for groups in s.regions]
        s.rays = panels.rays(np.column_stack([s.x, s.y]), self.camera)
        s.seed = s.predict(pose.points())
        s.reference = self.engine.patch.reference+s.seed-self.engine.patch.seed
        return s

    def prepare(self, proposal, shape):
        """Only the geometric sampling locations and Jacobian are cached.

        A directed optical displacement is normal to its line, so the
        tangential fraction in pg.strokes does not change with the current
        intensity. The native Jacobian is independent of the observed code.
        No live frame, hit mask, weight, residual or fit is kept here.
        """
        if self.layout is not None and self.layout[0] is proposal and self.layout[1] == shape:
            return self.layout[2]
        cam = self.camera
        pose = pg.Pose.read(proposal, cam)
        points, jac, da = pose.differential()
        uv, duv = pg.optical(cam, points, jac)
        need(uv.min() > 5. and np.all(uv < np.array(shape[::-1])-6.), "track_clipped")
        edge = self.strokes(points, uv)
        s = self.interior(pose, shape)
        _, lj = pg.strokes(edge.segments, uv, duv)
        rays = bundle.Interior(s.indices, np.column_stack([s.rays, s.ids]),
                               s.seed-s.cx_delta, np.ones(len(s.x)),
                               tuple(np.bincount(s.ids, minlength=3)))
        _, dj = pg.native(pose, rays, points, jac, da)
        j = np.vstack([lj.reshape(-1, 9), dj])
        j[:, 3:6] *= self.engine.model.angle
        geometry = pose, uv, edge, s, j
        if not proposal.flags.writeable:
            self.layout = (proposal, shape, geometry)
        return geometry

    def check(self, search, eyes, q, confidence):
        e, cam = self.engine, self.camera
        pose, uv, edge, s, j = self.prepare(search.corners, q.shape)
        le, wl, present = edge.measure(eyes)
        de, wd, count = s.measure(q, confidence)
        current, gain = witness_fold(s, s.seed, count, q, confidence)
        errors = np.concatenate([le, de])
        weight = np.concatenate([wl, wd])
        calibration = self.lock.calibration
        delta = (calibration.step(j, errors, weight) if calibration is not None
                 else irls(j, errors, weight, e.soft, e.reg))
        need(abs(delta[2]) < .31 and np.max(abs(delta[6:])) < 3., "outside_local_range")
        delta[3:6] *= e.model.angle
        fitted = pose.step(delta)
        corners = fitted.points()
        view = lines.projection(corners, cam)
        drift = float(np.linalg.norm(view-uv, axis=2).max())
        need(drift < 2.8 and np.array_equal(lines.facing(corners, cam), lines.facing(e.start, cam)),
             "incompatible_track")
        need(np.max(abs(np.log(fitted.side/e.model.length))) < np.log(1.03), "track_shape_change")
        native = float(np.median(abs((s.predict(corners)-current)[wd > 0])))
        shift = le.reshape(2, -1)-edge.predicted
        stencil = replace(edge.segments, target=edge.segments.target+shift[..., None]*edge.normal)
        contour = float(np.median(abs(stencil.distance(view).ravel()[wl > 0])))
        need(native < .30 and contour < .82, "poor_current_fit")
        peak, motion = self.photo.verify(eyes, q, confidence, corners, view)
        box = measure.geometry(fitted.side[[1, 2, 0]], corners, cam)
        shift = np.rint(np.median(view[0]-e.nominal[0], axis=0)).astype(int).tolist()
        return dict(box, method=e.family, fresh=True, evidence=dict(
            measured=count, lines=present, native_px=native, contour_px=contour,
            shift_px=drift, appearance=motion, peak_change=peak, registration_px=shift,
            differential=calibration is not None, fold_gain_px=gain,
            track_route="stereo_reprojection", **search.metrics))
