"""Analytic two-pose and no-depth examples. Never opens a real sensor."""
from types import SimpleNamespace
import time
from test_station import mg, config, rebind, compose, np
from test_field_corner import require, cv2, reject
from geometry_v11.studio.inspection import Inspection, frames8
from geometry_v11.studio.tracking import fit
from geometry_v11 import measure


def session(geom, first, width, height=120):
    # f and z both 594, so one front pixel represents one millimetre.
    top, start = 300-height, 335-width//2
    images = []
    for shift in (0, 30):
        f = np.full((480, 640), 152, "u1")
        f[top:300, start-shift:start+width-shift] = 47
        f[top+18:top+24, start+10-shift:start+width-20-shift] = 205
        images.append(cv2.GaussianBlur(f, (5, 5), .85))
    q = np.full((480, 640), 950, "u2")
    q[top:300, start:start+width] = 30*64
    f = compose(geom, q, np.full_like(q, 194, "u1"), *images)
    return [dict(f, frame_id=j, certificate=dict(f["certificate"], tick=899517*j))
            for j in range(first, first+8)]


def run():
    cv2.setNumThreads(1)
    geom = mg.FrameGeometry(rebind(config()))
    a = session(geom, 100, 206)
    b = session(geom, 170, 84)
    require(fit(measure.planes(a[-1]), measure.camera(geom), measure.describe(a[-1])["hw"])[0], "unseen face")
    rx = SimpleNamespace(closed=False, ring=a)
    rx.read = lambda now: (8, tuple(dict(f, seconds=now-.03) for f in rx.ring), 30., {})
    desk = Inspection(SimpleNamespace(geom=geom, rx=rx, fault=""))

    def call(mode, token=None):
        state = desk.start(mode, token)
        desk.job.join(10.)
        result = desk.status()
        require(result.get("phase") == "ready", str(result))
        item, pixels = desk.read(state["request"])
        require(pixels == rx.ring[-1]["raw"] and not item["live"] and not item["accuracy_verified"],
                "detached endpoint, false live or certification")
        return item

    try:
        first = call("first")
        require(first["outcome"] == "first" and first["box"] is None, "thickness invented")
        reject(lambda: desk.start("adjacent", "wrong"), "expired_front")
        rx.ring = b
        second = call("adjacent", first["token"])
        require(second["outcome"] == "two_poses", "pair failed")
        require(np.max(abs(np.asarray(second["box"]["dims"])-[206., 84., 120.])) < 1., "model size")
        require(not desk.status()["has_first"], "reusable single-use pose")
        reject(lambda: desk.start("adjacent", first["token"]), "expired_front")
        require(desk.read(first["request"])[1] is None, "released frame returned")
        desk.start("clear")
        require(desk.read(second["request"])[1] is None, "clear failed")
        reject(lambda: frames8(a[:-1]+[b[-1]], geom), "discontinuity")
        reject(lambda: frames8(a[:-1]+[dict(a[-1], generation=999)], geom), "profile_change")
        bad = dict(a[-1], certificate=dict(a[-1]["certificate"], loc_error=True))
        reject(lambda: frames8(a[:-1]+[bad], geom), "unverified_locator")
        require(call("measure")["outcome"] == "surface", "single view must abstain on volume")
        rx.closed = True
        reject(lambda: desk.start("measure"), "missing_frames")
    finally:
        desk.close()
    print("PASS two measured faces, hidden dimension veto, pairing, reset, expiry and identity")


if __name__ == "__main__":
    run()
