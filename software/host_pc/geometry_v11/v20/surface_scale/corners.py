"""Independent binocular keypoints. No model disparity or native-depth lookup."""
from dataclasses import dataclass
from hashlib import sha256

import numpy as np

from ...joint import lines
from ...panels import need
from ..registration.faces import panels


@dataclass(frozen=True, repr=False)
class Sites:
    xy: np.ndarray            # n x eye x 2, rectified sensor coordinates
    descriptor: np.ndarray    # eye x n x 128
    axis: np.ndarray          # 0 top, 1/2 walls (at most one visible per axis)
    displacement: np.ndarray  # pixel equivalent at the prior centre depth

    def take(self, ids):
        return Sites(self.xy[ids], self.descriptor[:, ids], self.axis[ids],
                     self.displacement[ids])


def exposures(frames, ev):
    need(len(frames) == 8 and all(f.shape == (480, 640) and not f.flags.writeable
                                  for f in frames)
         and all(ev.items[t] is frames[k] for t, k in enumerate((7, 3, 7))), "different_exposure")
    # No image digests are returned. Check both the acquisitions and the
    # planes consumed by the detector, to exclude replay of rectified inputs.
    for prefix in ("raw_", ""):
        seen = set()
        for f in frames:
            for eye in ("left", "right"):
                name = prefix+eye
                need(name in (f.dtype.names or ()) and f[name].dtype == np.uint8, "missing_eye")
                seen.add(sha256(np.ascontiguousarray(f[name])).digest())
        need(len(seen) == 16, "repeated_exposure")


def detect(part, crop, delta, matcher):
    """Same unrestricted rectangle in both eyes, including all D96 offsets."""
    (x, y), (x1, y1) = crop
    need(len(part) in (2, 4), "wrong_block")
    mask = np.zeros((y1-y, x1-x), np.uint8)
    mask[16:-16, 16:-16] = 255
    pair = []
    for eye in ("left", "right"):
        total = np.zeros_like(mask, np.uint16)
        for f in part:
            total += f[eye][y:y1, x:x1]
        pair.append(((total+len(part)//2)//len(part)).astype(np.uint8))
    found = matcher.pair(*pair, mask, mask, delta)
    xy = found.xy+np.array([x, y])
    need(xy.shape == (len(xy), 2, 2) and found.descriptor.shape == (2, len(xy), 128)
         and np.isfinite(xy).all() and np.isfinite(found.descriptor).all(), "invalid_detector")
    return xy, found.descriptor


def inside(xy, q):
    # Each half-space must contain the full subpixel LK square in BOTH
    # sensors. Extra room for bilinear interpolation and LK recentering.
    edge = np.roll(q, -1, axis=1)-q
    normal = edge[..., ::-1]*[-1., 1.]
    distance = ((xy[:, :, None]-q)*normal).sum(-1)
    return (distance >= 11.*abs(normal).sum(-1)).all(axis=(1, 2))


class Surface:
    def __init__(self, geom):
        self.geom = geom
        self.dc = float(geom.cam["fx"]*geom.cam["baseline_mm"]/geom.points[:, 2].mean())
        need(self.dc > 2., "invalid_centre_depth")
        vertices = lines.projection(geom.points, geom.cam)[0]
        self.crop = (np.maximum(0, np.floor(vertices.min(0)).astype(int)-[112, 16]),
                     np.minimum([640, 480], np.ceil(vertices.max(0)).astype(int)+[113, 17]))
        axes, _ = lines.basis(geom.points)
        self.views = {}
        for indices, roof, q in panels(geom.points, geom.cam):
            bits = np.bitwise_and(np.array(indices)[:, None], lines.BITS)
            fixed, = np.flatnonzero(np.ptp(bits, axis=0) == 0)
            n = axes[fixed]
            h = float((geom.points[indices[0]]-geom.middle)@n)
            need(abs(h) > 1.e-6 and (fixed == 0) == roof and fixed not in self.views,
                 "ambiguous_plane")
            self.views[int(fixed)] = (q, n/h)
        need(self.views, "no_visible_face")

    def locate(self, xy, desc):
        cam = self.geom.cam
        uv = xy.mean(axis=1)
        rays = np.column_stack(((uv[:, 0]-cam["cx"]+.5*cam["d_cx"])/cam["fx"],
                                (uv[:, 1]-cam["cy"])/cam["fy"], np.ones(len(uv))))
        axis = np.full(len(xy), -1, int)
        depth = np.zeros(len(xy))
        for face, (q, ratio) in self.views.items():
            mark = inside(xy, q)
            need((axis[mark] < 0).all(), "overlapping_faces")
            axis[mark] = face
            depth[mark] = cam["fx"]*cam["baseline_mm"]*(rays[mark]@ratio)
        du, dv = (xy[:, 0]-xy[:, 1]).T
        ok = (axis >= 0) & (du > 1.) & (du < 94.) & (du-cam["d_cx"] > 1.) & (abs(dv) < 1.25)
        need((depth[ok] > 0.).all(), "face_behind_camera")
        # d_obs = d_plane / s, exactly on the binocular midpoint ray.
        # No residual test, model-based D-window, or nearest-prior selection.
        shift = self.dc*((du[ok]-cam["d_cx"])/depth[ok]-1.)
        return Sites(xy[ok], desc[:, ok], axis[ok], shift)

    def observe(self, part, matcher, counts):
        xy, desc = detect(part, self.crop, self.geom.cam["d_cx"], matcher)
        counts.update(exposures=len(part), stereo=len(xy))
        found = self.locate(xy, desc)
        counts.update(interior=len(found.xy))
        return found


def independent_indices(sites):
    """Disjoint nominal LK squares in both eyes, in detector-response order."""
    keep = []
    for k, pair in enumerate(sites.xy):
        if keep and (np.max(abs(sites.xy[keep]-pair), axis=2) < 16.).any():
            continue
        keep.append(k)
    return np.asarray(keep, int)


def redetected(train, eligible, held, matcher):
    # Two-eye descriptor cycle. Nothing in this stage seeds LK or gets to
    # change which features were independently detected in either block.
    l, r = (matcher.backwards(x, y) for x, y in zip(train.descriptor, held.descriptor, strict=True))
    i = np.flatnonzero((l >= 0) & (l == r))
    j = l[i]
    motion = np.linalg.norm(train.xy[i]-held.xy[j], axis=2)
    valid = np.isin(i, eligible) & (train.axis[i] == held.axis[j]) & (motion.max(axis=1) <= 1.5)
    found = held.take(j[valid])
    keep = independent_indices(found)
    return i[valid][keep], found.take(keep)
