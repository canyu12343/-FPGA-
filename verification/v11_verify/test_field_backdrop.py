"""Challenge the optional brightness registration without touching real measurements."""
from test_field_support import case, require, np, cv2, m
from geometry_v11 import field_backdrop as backdrop, field_rim, field_support


def refuse(fn):
    try:
        fn()
    except m.NUMERIC:
        return
    raise AssertionError("bad background accepted")


def run():
    cv2.setNumThreads(1)
    rng = np.random.default_rng(7433)
    frames, cam = case(501., 14.)
    for eye in ("left", "right"):
        pixels = cv2.resize(rng.integers(20, 236, (144, 192), dtype="u1"),
                            (640, 480), interpolation=cv2.INTER_CUBIC)
        for f in frames:
            f[eye][:] = pixels
    old = backdrop.Backdrop(frames, cam)
    floor = field_support.estimate(frames, cam)[2]
    pair = field_rim.data8(frames)
    for plane in pair:
        plane.flags.writeable = False
    keep = [v.copy() for v in pair]

    def move(dx, dy, degrees=.16):
        mat = cv2.getRotationMatrix2D((320., 240.), degrees, 1.)
        mat[:, 2] += [dx, dy]
        out = [cv2.warpAffine(t, mat, (640, 480)) for t in pair[:2]]
        for image in out:
            image[106:245, 252:374] = 137
        return (*out, *pair[2:])

    current = move(-.51, -1.01)
    corrected, valid, stats = old.align(current, cam, floor)
    require(stats["max_motion_px"] < 4. and
            all(e["median_px"] < .35 for e in stats["eyes"]), "small pose change")
    require(not valid[:, :2].any() and valid[240, 320], "overlap mask")
    for a, b in zip(current, corrected):
        require(float(np.median(abs(a[valid]-b[valid]))) < 2., "sign of correction")
    require(all(np.array_equal(a, b) for a, b in zip(pair, keep)), "rewrote observation")
    for invalid in (move(12., 0.), move(.5, 0., 2.), (current[0], move(1., 0.)[1], *current[2:]),
                    (np.zeros_like(pair[0]), *current[1:])):
        refuse(lambda: old.align(invalid, cam, floor))
    refuse(lambda: old.align(current, dict(cam, fy=1.), floor))
    refuse(lambda: old.align(current, cam, dict(floor, down_deg=40.)))
    dots = rng.uniform(0, 60., (100, 2))
    refuse(lambda: backdrop.fit([(dots, dots), (dots, dots)], pair[0].shape))
    print("PASS rigid stereo light only, held-out grid, large and differential motion, wrong camera and local matches")


if __name__ == "__main__":
    run()
