"""A binocular pose *proposal* for one independently exposed stereo pair.

The keyframe is installed only after the stationary controller has published.
The previous observation can initialise an optical search, but never enters
its cost or substitutes a missing landmark. Final range and outline checks
are intentionally in a different module.
"""
from dataclasses import dataclass

import cv2
import numpy as np

from ..joint import lines
from ..panels import need


def faces(points, camera):
    """Corner indices of each face visible from both camera centres."""
    for high, axis in np.argwhere(lines.facing(points, camera)):
        bit = lines.BITS[axis]
        a, b = lines.BITS[lines.BITS != bit]
        yield high*bit+np.array([0, a, a+b, b])


def landmarks(eyes, points, uv, cam):
    """Visible vertices plus interior Shi-Tomasi points in cuboid coordinates.

    The homography only selects physical landmarks to search for in both
    views. No point from either image by itself supplies a new range.
    """
    quads = list(faces(points, cam))
    need(len(quads) >= 2, "no_binocular_corner")
    index = np.unique(np.concatenate(quads))
    weights = [np.eye(8)[index]]
    unit = np.array([[0., 0.], [1., 0.], [1., 1.], [0., 1.]], np.float32)
    for quad in quads:
        poly = uv[0, quad].astype("f")
        x, y, w, h = cv2.boundingRect(poly)
        if min(w, h) < 12:
            continue
        roi = eyes[0][y:y+h, x:x+w]
        keep = np.zeros(roi.shape, np.uint8)
        cv2.fillConvexPoly(keep, np.rint(poly-[x, y]).astype("i"), 255)
        keep = cv2.erode(keep, np.ones((11, 11), "u1"), borderValue=0)
        features = cv2.goodFeaturesToTrack(roi, 10, .008, 7., mask=keep, blockSize=5)
        if features is None:
            continue
        xy = features+np.asarray([x, y], np.float32)
        s, t = cv2.perspectiveTransform(xy, cv2.getPerspectiveTransform(poly, unit))[:, 0].T
        bary = np.zeros((len(s), 8))
        bary[:, quad] = np.column_stack([(1.-s)*(1.-t), s*(1.-t), s*t, (1.-s)*t])
        weights.append(bary)
    return np.vstack(weights), len(index)


@dataclass(frozen=True)
class Search:
    corners: np.ndarray
    metrics: dict


class Register:
    """Immutable keyframe. A new pair must close both optical round trips."""
    def __init__(self, eyes, engine, key):
        self.cam = engine.cam
        self.template = engine.start
        self.surface = lines.facing(self.template, self.cam)
        points = np.asarray(key["corners"], float)
        need(np.array_equal(lines.facing(points, self.cam), self.surface), "key_visibility")
        uv = lines.projection(points, self.cam)
        self.weights, self.vertices = landmarks(eyes, points, uv, self.cam)
        self.old = lines.projection(self.weights@points, self.cam)
        self.origin = self.template.mean(0)
        self.local = self.weights@self.template-self.origin
        self.focal = np.array([self.cam["fx"], self.cam["fy"]])
        self.pole = np.array([[self.cam["cx"], self.cam["cy"]],
                              [self.cam["cx"]-self.cam["d_cx"], self.cam["cy"]]])[:, None]
        lo = np.maximum(0, np.floor(uv.min((0, 1))).astype(int)-45)
        hi = np.minimum(eyes[0].shape[::-1], np.ceil(uv.max((0, 1))).astype(int)+46)
        crop = np.s_[lo[1]:hi[1], lo[0]:hi[0]]
        self.size = hi-lo
        self.offset = lo
        self.grey = tuple(im[crop].copy() for im in eyes)
        self.starts = (self.old-lo).astype("f")
        self.spans = np.ptp(self.old, axis=1)
        self.radius = np.linalg.norm(self.template-self.origin, axis=1).max()

    @staticmethod
    def follow(reference, current, begin, hint):
        params = dict(winSize=(15, 15), maxLevel=2,
                      flags=cv2.OPTFLOW_USE_INITIAL_FLOW,
                      criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 24, .015))
        finish, found, error = cv2.calcOpticalFlowPyrLK(reference, current, begin,
                                                       hint.copy(), **params)
        valid = found[:, 0].astype(bool) & np.isfinite(finish).all(1)
        finish[~valid] = begin[~valid]
        repeat, back, diff = cv2.calcOpticalFlowPyrLK(current, reference, finish,
                                                      begin.copy(), **params)
        valid &= back[:, 0].astype(bool) & (error[:, 0] < 12.) & (diff[:, 0] < 12.)
        valid &= np.linalg.norm(begin-repeat, axis=1) < .8
        valid &= ((finish >= 4.) & (finish < np.array(current.shape[::-1])-4.)).all(1)
        return finish, valid

    def coverage(self, valid):
        # No single small printed label is allowed to drag the whole object.
        need(np.count_nonzero(valid) >= 4 and
             np.ptp(self.old[:, valid], axis=1).min() > 9. and
             np.all(np.ptp(self.old[:, valid], axis=1) > .5*self.spans),
             "weak_track_coverage")
        for view in self.old:
            area = cv2.contourArea(cv2.convexHull(view[valid].astype("f")))
            full = cv2.contourArea(cv2.convexHull(view.astype("f")))
            need(area > .24*full, "collinear_track")

    def estimate(self, valid, observed):
        # The six increments are expressed in equivalent millimetres at
        # the surface to condition the normal equations. Neither eye fixes
        # depth. The translation is shared and x_right includes the baseline.
        xyz = self.local[valid]
        target = observed[:, valid]
        center, rotation = self.origin.copy(), np.eye(3)
        for _ in range(5):
            vectors = xyz@rotation.T
            world = vectors+center
            need(world[:, 2].min() > 60., "unphysical_track")
            predicted = lines.projection(world, self.cam)
            err = predicted-target
            g = np.empty((len(world), 3, 6))
            g[:, :, :3] = np.eye(3)
            g[:, :, 3:] = np.cross(np.eye(3), vectors[:, None]).transpose(0, 2, 1)/self.radius
            j = (g[None, :, :2]*self.focal[:, None]-
                 (predicted-self.pole)[..., None]*g[None, :, 2:3])/world[:, 2:, None]
            # A bad correspondence in either eye downweights the pair.
            worst = (err**2).sum(2).max(0)
            w = 1./np.hypot(1., np.sqrt(worst))
            jw = (j*w[:, None, None]).reshape(-1, 6).T
            normal = jw@j.reshape(-1, 6)
            need(np.linalg.cond(normal) < 1.e5, "track_rank")
            step = np.linalg.solve(normal, -jw@err.ravel())
            turn = step[3:]/self.radius
            need(np.linalg.norm(turn) < .40, "track_too_far")
            center += step[:3]
            rotation = cv2.Rodrigues(turn)[0]@rotation
            if np.linalg.norm(step) < .006:
                break
        need(.80 < center[2]/self.origin[2] < 1.25 and
             np.trace(rotation) > 1.+2.*np.cos(np.deg2rad(20.)), "outside_registered_range")
        return center+(self.template-self.origin)@rotation.T

    def propose(self, eyes, hint):
        guess = lines.projection(self.weights@hint, self.cam)
        # Move the *search window*, never the keyframe or the raw depth.
        # Bounding displacement per exposure avoids a fixed limit on the
        # total path and reduces work in both optical pyramids.
        move = np.rint(np.median(guess-self.old, axis=(0, 1))).astype(int)
        origin = np.clip(self.offset+move, 0, np.array(eyes[0].shape[::-1])-self.size)
        end = origin+self.size
        crop = np.s_[origin[1]:end[1], origin[0]:end[0]]
        # Corners always take precedence. Compute optical flow for printed
        # features only when they would enter the fit. This keeps the same
        # coverage and binocular residual requirements for both paths.
        observed = np.zeros_like(guess)
        chosen = np.zeros(len(self.weights), bool)
        for group in (slice(0, self.vertices), slice(self.vertices, len(chosen))):
            if group.start == group.stop:
                continue
            valid = np.ones(group.stop-group.start, bool)
            for eye in (0, 1):
                xy, ok = self.follow(self.grey[eye], eyes[eye][crop], self.starts[eye, group],
                                     (guess[eye, group]-origin).astype("f"))
                valid &= ok
                observed[eye, group] = xy+origin
            chosen[group] = valid & (abs(observed[0, group, 1]-observed[1, group, 1]) < 1.)
            if np.count_nonzero(chosen) >= 5:
                break
        self.coverage(chosen)
        corners = self.estimate(chosen, observed)
        projected = lines.projection(self.weights@corners, self.cam)
        e = np.linalg.norm(projected-observed, axis=2).max(0)
        inlier = chosen & (e < 1.4)
        self.coverage(inlier)
        need(inlier.sum() >= .70*chosen.sum() and np.median(e[chosen]) < .8, "track_residual")
        need(np.array_equal(self.surface, lines.facing(corners, self.cam)), "track_face_change")
        motion = np.linalg.norm(projected-self.old, axis=2)
        step = float(np.linalg.norm(projected-guess, axis=2).max())
        need(step < 36., "track_search_limit")
        corners.flags.writeable = False
        return Search(corners, dict(pair_count=int(inlier.sum()),
                                    vertex_count=int(inlier[:self.vertices].sum()),
                                    flow_px=float(np.median(e[chosen])),
                                    step_px=step, span_px=float(motion.max())))
