"""Analytic local-refit and failure tests. No hardware, field photos or BLIND inputs."""
from concurrent.futures import Future
import time
from test_studio_tracking import fake, require, cv2, np
from geometry_v11 import measure, panels, field_corner
from geometry_v11.studio import automatic
from geometry_v11.joint import current, lines


def fixture(distance, height, length, width, pitch):
    """Ray/plane intersection for two separate optical centres, no photo warps."""
    cam = dict(fx=610., fy=610., cx=320., cy=240., baseline_mm=30., d_cx=0.)
    angle = np.radians(34.)
    n = np.array([0., -np.cos(pitch), -np.sin(pitch)])
    chart = field_corner.Chart((n, 345.), cam)
    edge = -np.cos(angle)*chart.u+np.sin(angle)*chart.t
    other = np.sin(angle)*chart.u+np.cos(angle)*chart.t
    axes = np.stack([height*n, length*edge, width*other])
    center = distance*chart.t+(-chart.h+.5*height)*n
    base = center-.5*axes.sum(0)
    points = base+lines.COEFFICIENTS@axes
    shape = measure.geometry([length, width, height], points, cam)
    shape["method"] = "facets"
    v, u = np.indices((480, 640))
    rays = panels.rays(np.c_[u.ravel(), v.ravel()], cam)
    colors = []
    for eye in (0, 1):
        pos = np.array([eye*chart.B, 0., 0.])
        origin = ((pos-base)@axes.T)/(axes*axes).sum(1)
        along = (rays@axes.T)/(axes*axes).sum(1)
        along[abs(along) < 1.e-10] = 1.e-10
        a, b = -origin/along, (1.-origin)/along
        first, last = np.minimum(a, b), np.maximum(a, b)
        z = first.max(1)
        valid = (z <= last.min(1)) & (z > 0.)
        face = first.argmax(1)
        light = 26.+4.*np.cos(u.ravel()*.23)
        light[valid] = np.array([225., 87., 162.])[face[valid]]+5.*np.sin(z[valid]*.34)
        colors.append(cv2.GaussianBlur(light.reshape(480, 640).astype("f"), (5, 5), .84))
        if not eye:
            code = np.where(valid, chart.F*chart.B/np.maximum(z, 1.), 0.).reshape(480,640)
    return chart, shape, colors, code


def exposure(images, code, k):
    gen = np.random.default_rng(k)
    eyes = [np.clip(im+gen.normal(0., 1.7, im.shape), 0., 255.).astype("u1") for im in images]
    q = np.maximum(0., np.round(code*64.+gen.normal(0., 3., code.shape))).astype("u2")
    good = (code > 0.) & (gen.random(code.shape) > .14)
    q[~good] = 65535
    return (*eyes, q, np.where(good, 194, 0).astype("u1"))


def locked(engine):
    controller = automatic.Automatic(None)
    controller.pending = controller.serial, 10, 9000000, time.perf_counter()
    controller.job = Future()
    controller.job.set_result((engine, "", 320.))
    return controller


def run():
    cv2.setNumThreads(1)
    for z, dims in ((750., (154., 244., 142.)), (1220., (221., 346., 159.)),
                    (2100., (301., 489., 198.)), (3000., (326., 472., 256.))):
        chart, model, colors, code = fixture(z, *dims, np.arctan2(345.-dims[0]/2, z))
        left, right, q, c = exposure(colors, code, 4)
        engine = current.Refit(chart, (left, right), q, c > 0, model)
        cases = []
        for i in range(5):
            l, r, q0, c0 = exposure(colors, code, 102+i)
            box = engine.update((l, r), q0, c0)
            require(box["fresh"] and not box["accuracy_verified"], "bad assurance")
            cases.append(box["dims"])
        error = np.max(abs(np.array(cases)/model["dims"]-1.))
        require(error < .04 and np.max(np.ptp(cases, axis=0)) > 1.e-5, "unresponsive refit")
        # The next frame shifts disparity without moving the two contours.
        shifted = np.where(q0 < 6144, q0+7, q0).astype("u2")
        closer = engine.update((l, r), shifted, c0)
        require(closer["range_mm"] < box["range_mm"], "not using the new disparity")
        print(int(z), round(error*100., 3), "percent max deviation, supplied ideal initial pose")

    def step(ctrl, k, data, gen=1, sync=True, crc=True):
        record = fake(k, chart.cam, {}, gen)
        record["dt"] = .2 if sync else 1.2
        return ctrl.update([dict(frame_id=k, crc32=k if crc else k+1)], record, data)

    fresh = (l, r, q0, c0)
    for mode in ("right", "bad_mask", "range", "profile", "skew", "identity", "duplicate"):
        control = locked(engine)
        try:
            require(step(control, 11, fresh)["state"] == "checking", "no fresh check")
            result = step(control, 12, fresh)
            require(result["frame"] == result["crc"] == 12 and result["state"] == "live", "no publication")
            current_data = dict(right=(l, np.zeros_like(r), q0, c0),
                                bad_mask=(l, r, q0, c0*0),
                                range=(l, r, np.full_like(q0, 65535), c0)).get(mode, fresh)
            bad = step(control, 12 if mode == "duplicate" else 13, current_data,
                       2 if mode == "profile" else 1, mode != "skew", mode != "identity")
            require("box" not in bad and bad["state"] != "live", mode)
        finally:
            control.close()
    stale = locked(engine)
    stale.reset()
    require("box" not in step(stale, 14, fresh) and not stale.live, "expired worker")
    stale.close()
    print("PASS 20 new synthetic exposures, Q6 response, loss, motion gates, identity, stale worker")


if __name__ == "__main__":
    run()
