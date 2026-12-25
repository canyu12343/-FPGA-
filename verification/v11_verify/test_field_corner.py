"""Photometric and native Q6 checks with known analytical cuboids."""
from hallway_replay import DTYPE, m, np, cv2, require
from geometry_v11 import field_corner as wall, field_solve as solve, panels


def reject(fn, reason):
    try:
        fn()
    except m.NUMERIC as exc:
        require(reason in str(exc), "unexpected reason: "+str(exc))
        return
    raise AssertionError("invalid data accepted")


def cube(angle, distances=(400., 240., 285.), z=1750., pitch=14., roll=1.):
    """Intersect two rays per pixel with the three visible planes."""
    cam = dict(fx=603., fy=615., cx=322., cy=237., baseline_mm=30., d_cx=.4)
    theta, t, r = np.deg2rad([angle, pitch, roll])
    n = -np.array([np.sin(r)*np.cos(t), np.cos(r)*np.cos(t), np.sin(t)])
    u, view = panels.tangent(n).T
    chart = wall.Chart((n, 450.), cam)
    c, s = np.cos(theta), np.sin(theta)
    l, w, h = distances
    axes = np.array([n*h, (-s*u+c*view)*l, (c*u+s*view)*w])
    origin = -n*chart.h+view*z+u*80.
    bits = np.column_stack([(np.arange(8) & i) > 0 for i in (1, 2, 4)])
    vertices = origin+bits@axes
    y, x = np.indices((480, 640))
    uv = np.column_stack((x.ravel(), y.ravel()))
    rays = panels.rays(uv, cam)
    cloud, eyes = None, []
    for eye in (0, 1):
        start = np.array([cam["baseline_mm"]*eye, 0., 0.])
        ray = rays.copy()
        ray[:, 0] += eye*cam["d_cx"]/cam["fx"]
        value = np.full(len(ray), 85., "f")
        disp = np.zeros(len(ray), float)
        for i, gray in enumerate((132., 48., 201.)):
            normal = axes[i]
            q = (ray@normal)/((vertices[int(i == 0)]-start)@normal)
            xyz = start+ray/np.maximum(q[:, None], 1.e-9)
            coord = (xyz-origin)@np.linalg.inv(axes)
            hit = (q > 0.) & (coord.min(1) >= -1.e-6) & (coord.max(1) <= 1.000001)
            value[hit] = gray
            disp[hit] = q[hit]*cam["fx"]*cam["baseline_mm"]+cam["d_cx"]
        eyes.append(cv2.GaussianBlur(value.reshape(x.shape), (5, 5), .9))
        if eye == 0:
            measured = (disp > 0.)
            native = np.rint(disp*64.).astype("u2")
            px, py, a = chart.chart(uv[measured], native[measured]/64.)
            cloud = wall.Cloud(px, py, a, chart.h*a/chart.B-py)
            f = np.zeros(x.shape, DTYPE)
            f["disp_q"] = native.reshape(x.shape)
            f["conf"] = 194
    frames = [f.copy() for _ in range(8)]
    return chart, frames, eyes, cloud, vertices


def run():
    cv2.setNumThreads(1)
    for angle in (37., 57., 64.):
        chart, frames, eyes, cloud, vertices = cube(angle)
        cam = chart.cam
        sample = np.array([[60., 387.], [532., 88.], [348., 211.]])
        q = np.array([14., 7., 23.])
        x, y, a = chart.chart(sample, q)
        for eye in (0, 1):
            v = chart.project(x, y, a, eye)
            require(np.allclose(v, sample-eye*q[:, None]*[1., 0.]), "stereo chart")
            require(chart.sample(eyes[eye], x, y, a, eye)[1].all(), "sample lost")
        box, proof = solve.two_walls(chart, frames, eyes, cloud)
        print(angle, np.round(box["dims"], 2), proof["fit"]["native_median_px"])
        require(not box["accuracy_verified"], "candidate promoted")
        require(np.max(abs(np.array(box["dims"])/[400., 240., 285.]-1.)) < .02, "wrong lengths")
        require(np.max(np.linalg.norm(vertices-box["corners"], axis=1)) < 8., "wrong pose")
    reject(lambda: solve.two_walls(chart, frames, [eyes[0], eyes[1]*0.], cloud),
           "common_vertical")
    reject(lambda: solve.witness(vertices, frames[:4], cam), "eight_native")
    for f in frames[4:]:
        f["disp_q"] += 192
    reject(lambda: solve.witness(vertices, frames, cam), "native_sparse")
    require(not wall.observed(frames)[1].any(), "single-half witness")
    reject(lambda: wall.fit(np.array([[0., 3., 6.], [2.]*3, [.1]*3]), chart.F),
           "short_side")
    reject(lambda: wall.Profile(0., 15., 8., 14., .7).position(600., 30.), "crossed")
    reject(lambda: wall.Chart((-chart.n, chart.h), cam), "invalid_floor")
    print("PASS folded cuboids, 2-D reprojection, right dropout, split Q6 disagreement")


if __name__ == "__main__":
    run()
