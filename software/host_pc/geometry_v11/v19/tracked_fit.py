"""A reviewed shape should not jump to a different estimator on the next frame.

Native disparity on grazing faces and grayscale edges can have fixed offsets
from an independently reviewed metric anchor. Estimate *changes* of scale and
angular spans from the current observations relative to that calibration.
Then recover translation and orientation using the absolute observations.
Release checks still use absolute, uncorrected Q6 and optical residuals.
"""
import numpy as np

from .. import measure
from ..joint import lines
from ..panels import need


POSE = np.array([0, 1, 3, 4, 5])
METRIC = np.array([2, 6, 7, 8])


def irls(jac, errors, weights, soft, regularizer):
    x = np.zeros(jac.shape[1])
    for _ in range(3):
        robust = weights/np.hypot(1., (errors+jac@x)/soft)
        weighted = jac.T*robust
        x = np.linalg.solve(weighted@jac+regularizer, -weighted@errors)
    return x


class Differential:
    """Fixed calibration of probes; no access to any previous live outputs."""

    def __init__(self, engine, eyes):
        self.engine = engine
        boundary = engine.edges.measure(eyes)[0]
        native = engine.patch.seed-engine.patch.reference
        self.calibration = np.concatenate([boundary, native])
        self.orientation = engine.reg[np.ix_(POSE, POSE)]

    def step(self, jac, errors, weights):
        e = self.engine
        # A missing or weak sample has zero weight in BOTH solves. No anchor
        # observation is admitted in its place. Metric directions are scale
        # along the optical ray and the three independent side spans.
        x = irls(jac, errors-self.calibration, weights, e.soft, e.reg)
        absolute = errors+jac[:, METRIC]@x[METRIC]
        x[POSE] = irls(jac[:, POSE], absolute, weights, e.soft, self.orientation)
        return x

    def update(self, eyes, q, confidence):
        e = self.engine
        movement = e.signature.check(eyes)
        edge_error, line_weights, present = e.edges.measure(eyes)
        surface_error, depth_weights, counts = e.patch.measure(q, confidence)
        errors = np.concatenate([edge_error, surface_error])
        weights = np.concatenate([line_weights, depth_weights])
        x = self.step(e.jac, errors, weights)
        need(abs(x[2]) < .31 and np.max(abs(x[6:])) < 3., "outside_local_range")
        corners = e.model.vertices(x)
        view = lines.projection(corners, e.cam)
        shift = np.max(np.linalg.norm(view-e.nominal, axis=2))
        need(shift < 2.8 and
             np.array_equal(lines.facing(corners, e.cam), lines.facing(e.start, e.cam)),
             "moving_box")
        # Reproject the actual cuboid, not the centroid of the observed points.
        # The linear solve never gets to mark its own residuals as accurate.
        native_error = e.patch.predict(corners)-q[e.patch.y, e.patch.x]/64.
        raw_shift = edge_error.reshape(2, -1)-e.edges.predicted
        optical_error = e.edges.segments.distance(view)+raw_shift
        native = float(np.median(abs(native_error[depth_weights > 0])))
        contour = float(np.median(abs(optical_error.ravel()[line_weights > 0])))
        need(native < .30 and contour < .82, "poor_current_fit")
        sides = lines.basis(corners)[1]
        box = measure.geometry(sides[[1, 2, 0]], corners, e.cam)
        return dict(box, method=e.family, fresh=True, evidence=dict(
            measured=counts, lines=present, native_px=native, contour_px=contour,
            shift_px=float(shift), appearance=float(movement)))
