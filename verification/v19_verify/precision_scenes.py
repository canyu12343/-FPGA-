"""Deterministic analytic stereo stress scenes, never used to choose a model.

This is an optical and sensor-noise simulation of the metrology interface.
It does not instantiate AD-Census, SGM, the FPGA correlator or a network.
Each visible face is intersected independently for the two optical centres.
"""
from dataclasses import dataclass
from itertools import product
from functools import lru_cache

from dev_roll import cv2, np, require
from udp_contest_v9 import DTYPE

CAM = dict(fx=623., fy=623., cx=318.5, cy=239.5, d_cx=.125, baseline_mm=30.4)
SIZE = (480, 640)
DISTANCES = (500, 1000, 2000, 3000)


@dataclass(frozen=True)
class Scene:
    distance: int
    material: str
    angle: int
    form: str
    seed: int

    @property
    def dims(self):
        # Keep both bodies identical across distance, azimuth and illumination.
        return (315., 46. if self.form == "thin" else 137., 166.)


def matrix():
    index = 0
    for tier in DISTANCES:
        for material, form, angle in product(("print", "weak"), ("regular", "thin"), (0, 32)):
            index += 1
            yield Scene(tier, material, angle, form, 71000+index)
        yield Scene(tier, "floor", 0, "empty", 73000+tier)


@lru_cache(maxsize=2)
def rays(eye):
    row, col = np.indices(SIZE, dtype="f")
    left = CAM["cx"]-eye*CAM["d_cx"]
    return np.stack([(col-left)/CAM["fx"], (row-CAM["cy"])/CAM["fy"],
                     np.ones(SIZE, "f")], axis=-1)


def placement(scene):
    """World axes in the left-eye camera chart, dimensions in millimetres."""
    _, _, height = scene.dims
    elevation = 345.
    down = elevation-.5*height
    distance = np.sqrt(scene.distance**2-down**2)
    pitch = np.arctan2(down, distance)
    c, s = np.cos(pitch), np.sin(pitch)
    up, right, forward = np.array([[0., -c, -s], [1., 0., 0.], [0., -s, c]])
    center = right*(CAM["baseline_mm"]*.5)-up*down+forward*distance
    yaw = np.deg2rad(scene.angle)
    c, s = np.cos(yaw), np.sin(yaw)
    axes = np.stack([c*right+s*forward, -s*right+c*forward, up])
    return elevation, up, forward, center, axes


def render(scene, eye):
    """Visible radiance and first intersection along each ideal rectified ray."""
    elevation, up, forward, center, axes = placement(scene)
    origin = np.array([eye*CAM["baseline_mm"], 0., 0.])
    ray = rays(eye)
    z_ground = elevation/np.maximum(1.e-5, ray@-up.astype("f"))
    z_wall = 4950./np.maximum(1.e-5, ray@forward.astype("f"))
    depth = np.minimum(z_wall, z_ground)
    # Texture is evaluated at world points shared by the two viewpoints.
    x, z = origin[0]+depth*ray[..., 0], depth*(ray@forward.astype("f"))
    grey = 148.+13.*np.sin(.052*x+.013*z)+10.*np.cos(.097*x-.031*z)
    grey -= 8.*((x % 343. < 3.) | (z % 366. < 3.))
    grey = np.where(z_wall < z_ground, 105.+14.*np.cos(.044*x), grey)
    hit = np.zeros(SIZE, bool)
    if scene.form != "empty":
        half = .5*np.asarray(scene.dims)
        for k, direction in enumerate(axes):
            delta = (origin-center)@direction
            if abs(delta) <= half[k]:
                continue
            denominator = ray@direction.astype("f")
            numer = np.copysign(half[k], delta)-delta
            z = np.divide(numer, denominator, out=np.zeros_like(denominator),
                          where=abs(denominator) > 1.e-6)
            possible = (z > 0.) & (z < depth)
            y, x = np.nonzero(possible)
            point = origin-center+z[y, x, None]*ray[y, x]
            frame = point@axes.T
            ok = np.max(abs(frame)-half, axis=1) <= .001
            y, x, frame = y[ok], x[ok], frame[ok]
            a, b = [j for j in range(3) if k != j]
            u, v = frame[:, a], frame[:, b]
            contrast = 1. if scene.material == "print" else .06
            marks = ((u+7.) % 38. < 17.) & ((v+4.) % 16. < 5.)
            paper = (68., 118., 207.)[k]
            layer = paper+contrast*(13.*np.sin(.35*u+.21*v)-47.*marks)
            grey[y, x], depth[y, x], hit[y, x] = layer, z[y, x], True
        y, x = np.nonzero(hit)
        require(x.size and x.min() >= 6 and x.max() <= 633 and y.min() >= 6 and y.max() <= 473,
                "synthetic object cropped")
    return cv2.GaussianBlur(grey.astype("f"), (7, 7), .88), depth.astype("f")


def frames(scene):
    """Eight static exposures, with shared spatial and independent temporal errors."""
    rng = np.random.default_rng(scene.seed)
    left, z = render(scene, 0)
    right, right_z = render(scene, 1)
    fb = CAM["fx"]*CAM["baseline_mm"]
    exact = fb/z+CAM["d_cx"]
    y, x = np.indices(SIZE)
    col = np.rint(x-exact).astype(int)
    right_ok = abs(fb/right_z[y, col.clip(0, 639)]-fb/z) < .5
    aperture = cv2.dilate(exact, np.ones((5, 5), "u1"))-cv2.erode(exact, np.ones((5, 5), "u1"))
    common = right_ok & (col > 4) & (x <= 635) & (y > 4) & (y <= 475) & (aperture < 1.)
    # Derive the density of metric evidence from the rendered contrast.
    # Neither a surface mask nor a material label is copied into the stream.
    gx = cv2.Sobel(left, cv2.CV_32F, 1, 0, scale=.125)
    gy = cv2.Sobel(left, cv2.CV_32F, 0, 1, scale=.125)
    texture = cv2.blur(np.hypot(gx, gy), (9, 9))
    confidence = np.clip(texture/(texture+1.1), 0., 1.)
    stable = common & (rng.random(SIZE) < .12+.77*confidence)
    bias = cv2.resize(rng.standard_normal((60, 80)).astype("f"), (640, 480))
    error = rng.normal(0., .02)+bias*(.04+.08*(1.-confidence))
    for _ in range(8):
        result = np.empty(SIZE, DTYPE)
        for key, field in (("left", left), ("right", right)):
            noise = rng.standard_normal(SIZE, dtype="f")*1.25
            result[key] = np.clip(np.rint(field+noise), 0, 255).astype("u1")
            result["raw_"+key] = result[key]
        d = exact+error+rng.standard_normal(SIZE, dtype="f")*(.035+.065*(1.-confidence))
        code = np.rint(64.*d)
        keep = stable & (rng.random(SIZE) > .035) & (code > 0) & (code < 6144)
        result["disp_q"] = np.where(keep, code, 0).astype("u2")
        result["conf"] = np.where(keep, 0xc2, 0)
        result.flags.writeable = False
        yield result


def sensors():
    # Only immutable pixels and generic camera intrinsics cross the boundary.
    for scene in matrix():
        yield tuple(frames(scene)), dict(CAM)
