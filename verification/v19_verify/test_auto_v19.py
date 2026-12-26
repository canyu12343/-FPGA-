"""Independent synthetic exposures through the V19 controller, never hardware FPS.

No recorded media. Each camera intersects its own rays with a physical cuboid.
Hidden surfaces, occlusion order and apparent translation follow pinhole geometry.
The floor intentionally has no depth returns. The solver receives only the
immutable pixels, ordinary transport fields and calibration.
"""
from collections import deque
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import patch
import time
import zlib

from dev_roll import np, cv2, require
from test_scoped_motion import grid
from udp_contest_v9 import DTYPE
from geometry_v11 import field_corner, measure, panels
from geometry_v11.area_worker import Binding, decode
from geometry_v11.joint import lines
from geometry_v11.v19 import acquire, session


class Scene:
    """Fixed rig, two camera centres; motion is in mm in the camera chart."""

    def __init__(self, z=1220., h=221., length=346., width=159., yaw=34.):
        self.cam = dict(fx=610., fy=610., cx=320., cy=240., baseline_mm=30.4, d_cx=0.)
        pitch = np.arctan2(345.-h/2, z)
        normal = np.array([0., -np.cos(pitch), -np.sin(pitch)])
        chart = field_corner.Chart((normal, 345.), self.cam)
        angle = np.radians(yaw)
        edge = -np.cos(angle)*chart.u+np.sin(angle)*chart.t
        other = np.sin(angle)*chart.u+np.cos(angle)*chart.t
        self.axes = np.stack([h*normal, length*edge, width*other])
        self.center = z*chart.t+(-chart.h+.5*h)*normal
        self.pixel = self.center[2]/chart.F
        self.dims = np.asarray([length, width, h])
        self.background = np.broadcast_to(
            (46.+4.*np.cos(np.arange(640)*.23)).astype("f"), (480, 640))
        zero = np.zeros((480, 640), dtype="f")
        self.empty = (self.background, self.background, zero)

    def render(self, offset_px=0., away_mm=0.):
        tangent = np.asarray([0., self.axes[0, 2], -self.axes[0, 1]])
        tangent /= np.linalg.norm(tangent)
        base = self.center+np.array([self.pixel*offset_px, 0., 0.])+away_mm*tangent-.5*self.axes.sum(0)
        vertices = base+lines.COEFFICIENTS@self.axes
        bounds = lines.projection(vertices, self.cam)
        planes = []
        disparity = np.zeros((480, 640), dtype="f")
        for eye, uv in enumerate(bounds):
            # Only rasterise where the projected convex hull can be present.
            x0, y0 = np.maximum(0, np.floor(uv.min(0)).astype(int)-1)
            x1, y1 = np.minimum((640, 480), np.ceil(uv.max(0)).astype(int)+1)
            yy, xx = np.mgrid[y0:y1, x0:x1]
            rays = panels.rays(np.column_stack([xx.ravel(), yy.ravel()]), self.cam)
            orientation = self.axes.T / np.square(self.axes).sum(1)
            origin = (np.array([eye*self.cam["baseline_mm"], 0., 0.])-base)@orientation
            along = rays@orientation
            along[abs(along) < 1.e-10] = 1.e-10
            a, b = -origin/along, (1.-origin)/along
            first, last = np.minimum(a, b), np.maximum(a, b)
            z = first.max(1)
            good = (z <= last.min(1)) & (z > 0.)
            face = first.argmax(1)
            # A screen print fixed to the parcel, never to the camera.
            tau = origin+along[good]*z[good, None]
            light = (np.array([230., 106., 177.])[face[good]]+6.*np.sin(z[good]*.34)
                     +10.*np.cos(tau[:, 0]*24.)*np.sin((tau[:, 1]+tau[:, 2])*48.))
            yy, xx = yy.ravel()[good], xx.ravel()[good]
            image = self.background.copy()
            image[yy, xx] = light
            planes.append(cv2.GaussianBlur(image, (5, 5), .84))
            if not eye:
                disparity[yy, xx] = self.cam["fx"]*self.cam["baseline_mm"]/z[good]
        return *planes, disparity


def sample(render, number, fault=None):
    """A new pair of noisy observations every call with a distinct index."""
    gen = np.random.default_rng(number+314159)
    raw = np.empty((480, 640), dtype=DTYPE)
    for image, name in zip(render[:2], ("left", "right")):
        noisy = image+gen.integers(-3, 4, image.shape, dtype="i1")
        raw[name] = np.clip(noisy, 0., 255.)
        raw["raw_"+name] = raw[name]
    d = render[2]
    valid = (d > 0.) & (gen.integers(0, 100, d.shape, dtype="u1") >= 14)
    code = np.rint(d*64.)+gen.integers(-4, 5, d.shape, dtype="i1")
    raw["disp_q"] = np.where(valid, code, 65535)
    raw["conf"] = np.where(valid, 194, 0)
    if fault == "right":
        raw["raw_right"] = raw["right"] = 0
    if fault == "occlusion":
        for name in ("raw_right", "right", "raw_left", "left"):
            raw[name][202:279, 281:357] = 37
    if fault == "local":
        raw["raw_right"][235:245, 315:325] = raw["right"][235:245, 315:325] = 23
    if fault == "close_patch":
        raw["disp_q"][235:245, 315:325] = 42*64
        raw["conf"][235:245, 315:325] = 194
    if fault == "flat":
        raw["disp_q"][valid] = 15*64
    if fault == "no_depth":
        raw["disp_q"] = 65535
        raw["conf"] = 0
    if fault == "no_confidence":
        raw["conf"] = 0
    if fault == "nearer":
        raw["disp_q"][valid] += 128
    return raw.tobytes()


class Receiver:
    """Frame transport fixture. No sockets, live device or fake geometry."""

    def __init__(self, cam, rate):
        profile = SimpleNamespace(epoch=99 if rate == 42 else 97, calib_id=8, flags=0)
        self.geom = Binding(SimpleNamespace(cam=cam, wire=profile))
        self.geom.capture_class = rate
        self.ticks = 642512 if rate == 42 else 900000
        self.line = 1306 if rate == 42 else 1728
        self.ring = deque(maxlen=8)

    def emit(self, raw, k, *, segment=1, tick=None, skew=0., clock=None, loc=True, age=0.):
        if tick is None:
            tick = int(k)*self.ticks
        cert = dict(tick=tick & 0xffffffffffffffff, line_l=self.line,
                    line_r=self.line if clock is None else clock,
                    skew_lines=skew, loc_ok=loc, loc_error=not loc, found=False,
                    excluded=0, invalid=0, alert_ms=1., location_ms=1.)
        header = dict(frame_id=int(k) & 0xffffffff, crc32=zlib.crc32(raw),
                      generation=1, width=640, height=480, cfg_epoch=self.geom.wire.epoch,
                      calib_id=self.geom.wire.calib_id, flags=1, frac=6, certificate=cert)
        frame = decode(raw, header)
        frame["seconds"] = time.perf_counter()-age
        meta = dict(measure.describe(frame), rx_generation=segment, loc_ok=loc,
                    loc_error=not loc, origin="synthetic", live=False)
        self.ring.append(frame)
        return self.ring, meta, measure.planes(frame)


def verify(result, args, expect):
    state = result["state"]
    require(state in expect, (state, result.get("reason"), expect))
    if state != "live":
        require("box" not in result, "previous model leaked")
        return
    f = args[0][-1]
    box = result["box"]
    ev = box["evidence"]
    require(result["frame"] == f["frame_id"] and f["crc32"] == result["crc"] and
            result["initial"] != result["frame"] and result["support"] >= 2 and
            box["fresh"] and not box["accuracy_verified"] and
            np.count_nonzero(ev["measured"]) >= 2 and ev["native_px"] < .30 and
            ev["contour_px"] < .82, "stale or unsupported box")


def physical(rate, mode):
    scene = Scene()
    fixed = scene.render()
    driver = Receiver(scene.cam, rate)
    auto = session.Automatic(driver.geom, grid(), refinement=mode)
    positions = [0]*13+list(range(1, 8))+[7]*4+list(range(6, -1, -1))+[0]*4
    try:
        limits = []
        for k, pos in enumerate(positions, 1):
            raw = sample(scene.render(pos) if pos else fixed, k)
            args = driver.emit(raw, k)
            result = auto.update(*args)
            if k < 8:
                check = ("waiting",)
            elif k == 8:
                check = ("discovering",)
                # Test the worker/GUI handoff deterministically. This is a
                # functional test, never an estimate of sensor throughput.
                auto.job.result(timeout=8.)
            elif k == 9 or positions[k-2] != pos or positions[k-3] != pos:
                check = ("checking", "lost")
            else:
                check = ("live",)
            verify(result, args, check)
            if result["state"] == "live":
                model = result["box"]
                require(model["evidence"]["differential"] == (mode == "refine"), "wrong tracker")
                limits.append(np.max(abs(np.array(model["dims"])/scene.dims-1.)))
                require(abs(model["xyz"][0]/scene.pixel-pos) < 1.25, "position did not track")
        for k in range(len(positions)+1, len(positions)+4):
            args = driver.emit(sample(scene.empty, k), k)
            verify(auto.update(*args), args, ("lost", "waiting"))
        log = auto.report()
        require(max(limits) < .04 and log["counts"]["withdrawn"] == 3 and
                log["counts"]["reacquired"] == 2 and log["counts"]["registered"] > 0 and
                log["counts"]["published"] == len(limits), "motion or accounting")
        print("analytic trajectory", rate, mode, log["states"],
              "worst side %", round(100*max(limits), 3))
    finally:
        auto.close()


def stationary():
    for case in ((750., 154., 244., 142.), (1220., 221., 346., 159.),
                 (2100., 301., 489., 198.), (3000., 326., 472., 256.)):
        scene = Scene(*case)
        rendering = scene.render()
        raw = [np.frombuffer(sample(rendering, k), DTYPE).reshape(480, 640) for k in range(8)]
        try:
            acquire.cold(raw, scene.cam)
        except measure.NUMERIC as exc:
            require(str(exc) in acquire.NO_FLOOR, "wrong rejection")
        else:
            raise AssertionError("no measured floor")
        result = acquire.cold(raw, scene.cam, uprights=True)
        require(result.trace["floor_observed"] is False and "floor" not in result.trace,
                "inferred floor exposed")
        err = 100.*np.max(abs(np.array(result.proposal["dims"])/scene.dims-1.))
        require(err < 4., "implausible analytic cuboid")
        print("no floor", int(case[0]), "side error %", round(err, 3))
    for case in ((520., 184., 270., 118.), (740., 154., 244., 142.)):
        scene = Scene(*case, yaw=0.)
        render = scene.render()
        raw = [np.frombuffer(sample(render, k), DTYPE).reshape(480, 640) for k in range(8)]
        state = acquire.cold(raw, scene.cam, uprights=True)
        require(state.trace["source"] == "roof_and_wall" and
                state.trace["floor_observed"] is False, "incorrect roof provenance")
        error = np.max(abs(np.asarray(state.proposal["dims"])/scene.dims-1.))
        require(error < .04, "missing frontal extent")
        print("frontal, no floor", int(case[0]), "side error %", round(100.*error, 3))
    scene = Scene()
    fixed = scene.render()
    for fault in ("empty", "right", "flat", "no_depth", "no_confidence", "moved", "single"):
        base = scene.empty if fault == "empty" else Scene(yaw=0.).render() if fault == "single" else fixed
        frames = [np.frombuffer(sample(scene.render(8.) if fault == "moved" and i == 4 else base,
                                       i, fault), DTYPE).reshape(480, 640) for i in range(8)]
        try:
            acquire.cold(frames, scene.cam, uprights=True)
        except measure.NUMERIC:
            continue
        raise AssertionError(fault+" accepted as a fresh cuboid")


def guard_cases(mode):
    """Inject malformed observations around one actually solved seed."""
    scene = Scene()
    fixed = scene.render()
    raw = [sample(fixed, i) for i in range(14)]
    example = Receiver(scene.cam, 42)
    for k in range(8):
        example.emit(raw[k], k)
    solved = acquire.initialize(example.geom, tuple(example.ring), refinement=mode)
    require(solved[0] is not None, solved[1])
    faults = ("old_crc", "seed_crc", "held_left", "held_right", "held_pair",
              "skew", "generation", "duplicate_id",
              "gap", "line", "tick", "meta", "crc", "age", "detached", "loc",
              "occlusion", "local", "close_patch", "right", "no_confidence",
              "no_depth", "nearer", "empty")
    for fault in faults:
        driver = Receiver(scene.cam, 42)
        ctrl = session.Automatic(driver.geom, refinement=mode)
        done = Future()
        done.set_result(solved)
        try:
            with patch.object(ctrl.pool, "submit", return_value=done):
                for k in range(11):
                    args = driver.emit(raw[k], k)
                    result = ctrl.update(*args)
                    if k >= 9:
                        verify(result, args, ("live",))
                blob = raw[11]
                if fault == "old_crc":
                    blob = raw[8]
                if fault == "seed_crc":
                    blob = raw[1]
                if fault in ("held_left", "held_right", "held_pair"):
                    patch_frame = np.frombuffer(blob, DTYPE).copy()
                    prior = np.frombuffer(raw[8], DTYPE)
                    for eye in ("left", "right"):
                        if fault in ("held_"+eye, "held_pair"):
                            patch_frame[eye] = prior[eye]
                            patch_frame["raw_"+eye] = prior["raw_"+eye]
                    blob = patch_frame.tobytes()
                if fault in ("occlusion", "local", "close_patch", "right", "no_confidence",
                             "no_depth", "nearer", "empty"):
                    blob = sample(scene.empty if fault == "empty" else fixed, 11, fault)
                options = {"skew": dict(skew=-1.4), "generation": dict(segment=2),
                           "line": dict(clock=1792), "tick": dict(tick=11),
                           "age": dict(age=.32), "loc": dict(loc=False)}.get(fault, {})
                k = 10 if fault == "duplicate_id" else 12 if fault == "gap" else 11
                ring, meta, data = driver.emit(blob, k, **options)
                if fault == "meta":
                    meta["frame"]["id"] += 1
                if fault == "crc":
                    ring[-1]["crc32"] ^= 1
                if fault == "detached":
                    data = measure.planes(ring[-2])
                verify(ctrl.update(ring, meta, data), (ring, meta, data),
                       ("unavailable", "checking", "discovering", "lost", "waiting"))
                require(ctrl.report()["counts"]["withdrawn"] == 1, "missing withdrawal")
        finally:
            ctrl.close()
    print(mode, "faults blocked on next observation", len(faults))


def concurrent_reset():
    """A worker finishing after a decoder reset can never publish its result."""
    scene = Scene()
    fixed = scene.render()
    driver = Receiver(scene.cam, 42)
    control = session.Automatic(driver.geom)
    pending = Future()
    try:
        with patch.object(control.pool, "submit", return_value=pending):
            for k in range(8):
                args = driver.emit(sample(fixed, k), k)
                control.update(*args)
            require(control.job is pending, "missing worker")
            old = tuple(driver.ring)
            # Switch RX generation while the prior job is still running.
            args = driver.emit(sample(fixed, 8), 8, segment=2)
            verify(control.update(*args), args, ("discovering",))
            candidate = acquire.initialize(driver.geom, old)
            require(candidate[0] is not None, candidate[1])
            pending.set_result(candidate)
            args = driver.emit(sample(fixed, 9), 9, segment=2)
            verify(control.update(*args), args, ("waiting",))
            require(control.live is None and control.job is None and
                    control.report()["counts"]["orphaned"] == 1 and
                    control.reason == "cross_segment_window", "old acquisition crossed a reset")
    finally:
        control.close()


def rollover(mode):
    scene = Scene()
    fixed = scene.render()
    driver = Receiver(scene.cam, 42)
    control = session.Automatic(driver.geom, refinement=mode)
    try:
        for k in range(13):
            args = driver.emit(sample(fixed, k), k+(1 << 32)-10, tick=(k-10)*driver.ticks)
            result = control.update(*args)
            if k == 7:
                control.job.result(timeout=8.)
            elif k >= 9:
                verify(result, args, ("live",))
        # Deliberately force the same calibrated parcel to report larger Q6
        # without moving its outline. The current range must respond.
        old = result["box"]["rig_range_mm"]
        raw = np.frombuffer(sample(fixed, 13), DTYPE).copy()
        valid = raw["disp_q"] < 6144
        raw["disp_q"][valid] += 7
        args = driver.emit(raw.tobytes(), 3, tick=3*driver.ticks)
        result = control.update(*args)
        verify(result, args, ("live",))
        require(result["box"]["rig_range_mm"] < old-.25, "frozen geometry")
    finally:
        control.close()


if __name__ == "__main__":
    cv2.setNumThreads(1)
    stationary()
    for mode in ("seed", "refine"):
        for rate in (42, 30):
            physical(rate, mode)
        guard_cases(mode)
        rollover(mode)
    concurrent_reset()
    print("PASS independent synthetic exposures only")
