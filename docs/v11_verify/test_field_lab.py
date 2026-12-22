"""Synthetic, deterministic adversarial checks for alternate support and panel geometry."""
from test_field_corner import cube, reject, np, cv2, require
from test_field_support import case
from geometry_v11.field_lab import background, floor, panel, rim, solve, top


def rectangle():
    cam = dict(fx=600., fy=600., cx=320., cy=240., d_cx=0., baseline_mm=30.)
    eyes = []
    for shift in [0, 30]:
        img = np.full((480, 640), 155, "u1")
        img[155:295, 186-shift:436-shift] = 52
        img[190:233, 280-shift:383-shift] = 202
        eyes.append(cv2.GaussianBlur(img, (5, 5), .9))
    d = np.full((480, 640), 12*64, "u2")
    d[155:295, 186:436] = 30*64
    c = np.full(d.shape, 194, "u1")
    return (*eyes, d, c), cam, dict(x0=230, y0=185, x1=380, y1=260, z_mm=600.)


def check_plane():
    data, cam, seed = rectangle()
    view = panel.observe(data, cam, seed)
    require(view["box"] is None and not view["plane"]["thickness_observed"], "unobserved thickness")
    require(max(abs(np.sort(view["plane"]["observed"])-[140., 250.])) < 1., "wrong borders")
    reject(lambda: panel.observe(data, cam, None), "no_seed")
    reject(lambda: panel.observe(data, cam, dict(seed, z_mm=970)), "unverified_seed")
    reject(lambda: panel.observe((data[0], data[1]*0, *data[2:]), cam, seed), "no_lines")
    data[2][:] = 30*64
    try:
        panel.observe(data, cam, seed)
    except ValueError:
        pass
    else:
        raise AssertionError("ink alone became geometry")


def check_floor():
    for h, theta in ((350., 16.), (447., 10.5), (785., 26.)):
        frames, cam = case(h, theta, -1.4)
        chart, info = floor.estimate(frames, cam)
        require(abs(chart.h/h-1.) < .005 and abs(info["down_deg"]-theta) < .15, "support angle")
    reject(lambda: floor.estimate(frames[:7], cam), "eight_native")
    a, _ = case(350., 16.)
    b, _ = case(710., 29.)
    reject(lambda: floor.estimate(a[:4]+b[4:], cam), "inconsistent_floor")
    frames[2]["raw_right"][152:174, 233:249] = 215
    require(solve.run(frames, cam)["combined"]["reason"] == "moved_surface", "motion")


def check_support():
    grid = np.indices((8, 8)).reshape(2, -1).T*[80., 60.]+[40., 30.]
    shift = np.array([25., -3.])
    pairs = [(grid, grid+shift), (grid+2., grid+2.+shift)]
    mat, metrics = background.pair_fit(pairs, (480, 640))
    require(np.allclose(background.warp(grid, mat), grid+shift), "two-eye reprojection")
    require(metrics["metric_source"] == "current_native_only", "old Q6 leakage")
    reject(lambda: background.pair_fit(pairs[:1], (480, 640)), "both_eyes")
    reject(lambda: background.pair_fit([(grid, grid+55.)]*2, (480, 640)), "unrelated_scene")
    x = np.arange(23)
    keep = x < 17
    all_rays = x >= 0
    require(np.array_equal(rim.common(2.*keep, keep, all_rays), keep), "inward printed stripe")
    require(np.array_equal(rim.common(.2*keep, keep, all_rays), all_rays), "polarity transition")


def check_solid():
    for angle in (52., 71., 90.):
        for z, dims, pitch in ((1100., (310., 205., 190.), 16.), (760., (250., 115., 180.), 23.)):
            chart, frames, eyes, _, _ = cube(angle, dims, z, pitch, roll=-2.)
            b, proof = top.solve(chart, frames, eyes)
            require(max(abs(np.asarray(b["dims"])/dims-1.)) < .01, "lid geometry")
            require(proof["rear_support"]["fraction"] > 0., "unobserved lid")
            require(b["accuracy_verified"] is False, "overclaim")
    a = solve.combine(b, b)
    require(a["dual_support"] and "dims" in a, "consensus")
    for rival in (dict(b, dims=np.asarray(b["dims"])*1.2), dict(b, xyz=np.asarray(b["xyz"])+100.)):
        require(solve.combine(b, rival).get("reason") == "independent_fits_disagree", "ignored conflict")
    require(solve.combine({}, {}).get("reason") == "missing_views", "empty")
    model, proof = solve.sensitivity(a, chart.cam, dict(chart.cam, baseline_mm=29.))
    require(np.allclose(np.asarray(a["dims"])*29./30., model["dims"]), "scale")
    require(proof["diagnostic_only"] and proof["max_error_px"] < 1.e-5, "reprojection")
    reject(lambda: solve.sensitivity(a, chart.cam, dict(chart.cam, fx=700.)), "different_rays")


def run():
    cv2.setNumThreads(1)
    for check in [check_plane, check_support, check_floor, check_solid]:
        check()
        print("PASS", check.__name__, flush=True)


if __name__ == "__main__":
    run()
