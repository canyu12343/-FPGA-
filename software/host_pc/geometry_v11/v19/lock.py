"""Frame-local registration and two-eye remeasurement.

A coarse integer image displacement proposes probe addresses only. All samples
in the subsequent fit come from the current frame, in the hardware coordinates.
No shifted camera intrinsics, filled depth, temporal averaging or dimension LUT.
"""
from copy import copy
from dataclasses import replace

import cv2
import numpy as np
from udp_contest_v9 import reliable

from .. import measure, panels
from ..joint import lines, bundle
from ..optics import projective as pg
from ..panels import need
from .tracked_fit import Differential, irls


class LocalChange:
    """A small hand or sticker can evade a whole-hull appearance statistic.

    Check coherent interior patches in each eye independently. Registration
    only selects the footprint. No raw depth is shifted or interpolated.
    """
    def __init__(self, engine, eyes, stable):
        self.bank = []
        self.cam = engine.cam
        self.stable = False
        for image, uv in zip(eyes, engine.nominal, strict=True):
            hull = cv2.convexHull(uv.astype("f"))
            x, y, w, h = cv2.boundingRect(hull)
            need(x >= 0 and y >= 0 and x+w <= image.shape[1] and y+h <= image.shape[0],
                 "clipped_change")
            mask = np.zeros((h, w), "u1")
            local = np.rint((hull-[x, y])*16.).astype("i")
            cv2.fillConvexPoly(mask, local, 1, shift=4)
            inside = cv2.erode(mask, np.ones((5, 5), "u1"), borderValue=0).astype(bool)
            if not self.bank and stable is not None:
                self.stable = stable[y:y+h, x:x+w].copy()
            self.bank.append((uv, x, y, image[y:y+h, x:x+w].copy(), inside))

    @staticmethod
    def patch(mask):
        # 6x6 neighbourhoods, as for the eight-exposure change detector.
        return int(cv2.boxFilter(mask.astype("u1"), cv2.CV_16U, (6, 6), normalize=False,
                                 borderType=cv2.BORDER_CONSTANT).max())

    def check(self, eyes, q, confidence, box):
        peak = 0
        for key, image, (uv, x, y, anchor, inside) in zip(
                ("left", "right"), eyes, self.bank, strict=True):
            dx, dy = np.rint(np.median(np.asarray(box[key])-uv, axis=0)).astype(int)
            h, w = anchor.shape
            region = np.s_[y+dy:y+dy+h, x+dx:x+dx+w]
            need(x+dx >= 0 and y+dy >= 0 and image[region].shape == inside.shape, "clipped_change")
            delta = cv2.subtract(image[region], anchor, dtype=cv2.CV_16S)
            subset = delta[::4, ::4][inside[::4, ::4]]
            offset = int(np.median(subset)) if len(subset) else 0
            change = abs(delta-offset)
            peak = max(peak, self.patch((change > 28) & inside))
            need(peak < 32, "local_occlusion")
            if key == "left":
                z_min = min(v[2] for v in box["corners"])
                limit = self.cam["fx"]*self.cam["baseline_mm"]/z_min+self.cam["d_cx"]
                code = q[region]
                # A textureless patch can briefly produce consistent-looking
                # but unrepeatable SGM codes. Require an existing stereo ray
                # or an independently changed optical patch at that location.
                nearer = ((code > (limit+1.)*64.) & reliable(code, confidence[region]) &
                          ((confidence[region] & 192) == 192) & inside &
                          (self.stable | (change > 9)))
                need(self.patch(nearer) < 24, "nearer_occlusion")
        return peak


class Motion:
    """Patch votes, restricted to the binocular hull. No full-frame optical flow."""
    radius = 10

    def __init__(self, eyes, projections):
        self.samples = []
        for image, xy in zip(eyes, projections, strict=True):
            hull = cv2.convexHull(xy.astype("f"))
            x, y, w, h = cv2.boundingRect(hull)
            half = max(4, min(12, min(w, h)//5))
            cx = np.linspace(x+half, x+w-half, 5).astype(int)
            cy = np.linspace(y+half, y+h-half, 5).astype(int)
            kept = []
            for i in cy:
                for j in cx:
                    if cv2.pointPolygonTest(hull, (float(j), float(i)), True) < half*.55:
                        continue
                    top, left = i-half, j-half
                    if min(top, left, image.shape[0]-i-half, image.shape[1]-j-half) < self.radius:
                        continue
                    template = image[top:i+half, left:j+half].copy()
                    kept.append((float(template.std()), top, left, template))
            self.samples.append(sorted(kept, reverse=True, key=lambda t: t[0])[:8])

    def propose(self, eyes):
        r = self.radius
        deltas = []
        for image, bank in zip(eyes, self.samples, strict=True):
            scores = []
            for s, y, x, template in bank:
                if s < 4.:
                    continue
                h, w = template.shape
                target = image[y-r:y+h+r, x-r:x+w+r]
                scores.append(cv2.matchTemplate(target, template, cv2.TM_CCOEFF_NORMED))
            need(len(scores) >= 2, "untextured_motion")
            field = np.mean(scores, axis=0)
            _, strength, _, loc = cv2.minMaxLoc(field)
            delta = np.array(loc)-r
            need(strength > .70 and np.max(abs(delta)) < r, "no_translation_consensus")
            deltas.append(delta)
        need(np.max(abs(deltas[0]-deltas[1])) <= 1, "asymmetric_motion")
        return tuple(map(int, deltas[0]))


def translated(engine, eyes, q, conf, offset, calibration=None):
    """One Gauss-Newton linearization on true left rays and both current outlines."""
    dx, dy = offset
    shape = engine.model
    original = engine.start
    camera = engine.cam
    delta = np.asarray([dx, dy, 0.])*shape.scale
    world = original+delta
    pose = pg.Pose.read(world, camera)
    p, j, da = pose.differential()
    uv, duv = pg.optical(camera, p, j)
    need(np.min(uv) > 4. and np.all(uv < np.array(q.shape[::-1])-5.), "motion_outside")
    need(np.array_equal(lines.facing(original, camera), lines.facing(p, camera)), "visibility_change")
    signature = copy(engine.signature)
    signature.bank = [((y+dy, x+dx), a) for ((y, x), a) in signature.bank]
    for ((yy, xx), _) in signature.bank:
        need(yy.min() >= 0 and yy.max() < q.shape[0] and xx.min() >= 0 and xx.max() < q.shape[1],
             "signature_outside")
    movement = signature.check(eyes)

    # Linear interpolation is allowed only for grayscale boundary profiles.
    edges = copy(engine.edges)
    edges.maps = [(x+dx, y+dy) for x, y in edges.maps]
    residual, line_weight, present = edges.measure(eyes)
    disp = residual.reshape(2, -1)-edges.predicted
    target = edges.segments.target+np.asarray(offset)+disp[..., None]*edges.normal
    stencil = replace(edges.segments, target=target)
    line_error, line_jac = pg.strokes(stencil, uv, duv)

    # Read raw uint16 Q6 codes, never interpolate a disparity sample.
    surf = copy(engine.patch)
    surf.x, surf.y = surf.x+dx, surf.y+dy
    need(surf.x.min() >= 0 and surf.y.min() >= 0 and surf.x.max() < q.shape[1] and
         surf.y.max() < q.shape[0], "depth_outside")
    surf.rays = panels.rays(np.column_stack([surf.x, surf.y]), camera)
    surf.seed = surf.predict(world)
    # The drift witness remains relative to its real physical surface.
    surf.reference = engine.patch.reference+surf.seed-engine.patch.seed
    raw_err, depth_weight, count = surf.measure(q, conf)
    face_count = np.zeros(3, dtype=int)
    face_count[surf.supported] = count
    observation = bundle.Interior(surf.indices, np.column_stack([surf.rays, surf.ids]),
                                  surf.seed-raw_err-surf.cx_delta, depth_weight, tuple(face_count))
    depth_error, depth_jac = pg.native(pose, observation, p, j, da)
    errors = np.r_[line_error.ravel(), depth_error]
    weights = np.r_[line_weight, depth_weight]
    jac = np.vstack([line_jac.reshape(-1, 9), depth_jac])
    jac[:, 3:6] *= shape.angle
    x = (calibration.step(jac, errors, weights) if calibration is not None else
         irls(jac, errors, weights, engine.soft, engine.reg))
    need(abs(x[2]) < .31 and np.max(abs(x[6:])) < 3., "outside_local_range")
    x[3:6] *= shape.angle
    updated = pose.step(x)
    corners = updated.points()
    view = lines.projection(corners, camera)
    drift = float(np.max(np.linalg.norm(view-uv, axis=2)))
    need(drift < 2.8 and np.array_equal(lines.facing(corners, camera), lines.facing(p, camera)),
         "moving_box")
    native = float(np.median(abs(observation.error(corners, camera)[depth_weight > 0])))
    contour = float(np.median(abs(stencil.distance(view).ravel()[line_weight > 0])))
    need(native < .30 and contour < .82, "poor_current_fit")
    box = measure.geometry(updated.side[[1, 2, 0]], corners, camera)
    return dict(box, method=engine.family, fresh=True, evidence=dict(
        measured=count, lines=present, native_px=native, contour_px=contour, shift_px=drift,
        appearance=float(movement), registration_px=[dx, dy]))


class Lock:
    """The anchor is immutable. The stream is responsible for timing and freshness."""
    def __init__(self, engine, eyes, *, differential=False, stable=None):
        self.engine = engine
        self.calibration = Differential(engine, eyes) if differential else None
        self.warp = Motion(eyes, engine.nominal)
        self.change = LocalChange(engine, eyes, stable)

    def update(self, eyes, q, conf):
        try:
            box = (self.calibration or self.engine).update(eyes, q, conf)
            box["evidence"]["registration_px"] = [0, 0]
        except measure.NUMERIC as rejected:
            try:
                shift = self.warp.propose(eyes)
            except measure.NUMERIC:
                raise rejected from None
            if shift == (0, 0):
                raise
            box = translated(self.engine, eyes, q, conf, shift, self.calibration)
        box["evidence"]["differential"] = self.calibration is not None
        box["evidence"]["peak_change"] = self.change.check(eyes, q, conf, box)
        return box
