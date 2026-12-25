"""Locate a bounded planar target from measured depth without needing a floor.

The FPGA region is a proposal, often just the textured logo. Expand by
measured coplanarity, then require independent endpoints in both optical
images. One rectangle does not observe thickness or the solid's centre.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from .. import field_edges, measure, panels as p, visible
from ..panels import need
from udp_contest_v9 import reliable


@dataclass(frozen=True)
class Surface:
    normal: np.ndarray
    distance: float
    error: float
    center: np.ndarray
    basis: np.ndarray
    scale: float
    xy: np.ndarray
    samples: np.ndarray


def points(data, cam, seed):
    """Challenge the FPGA seed independently. Join only supported neighbouring cells."""
    q, c = data[2:]
    height, width = q.shape
    x0, y0, x1, y1, ref = (float(seed[k]) for k in ("x0", "y0", "x1", "y1", "z_mm"))
    need(0 <= x0 < x1 < width and 0 <= y0 < y1 < height and ref > 0., "invalid_seed")
    w, h = x1-x0+1., y1-y0+1.
    step = max(1, min(4, int(np.sqrt(w*h/2000.))))
    a, b = max(0, int(x0-max(w, 36.))), max(0, int(y0-max(h, 36.)))
    patch = (slice(b, int(y1+max(h, 36.))+1, step), slice(a, int(x1+max(w, 36.))+1, step))
    raw, conf = q[patch], c[patch]
    good = reliable(raw, conf) & ((conf & 192) == 192)
    v, u = np.nonzero(good)
    x, y = a+step*u, b+step*v
    d = raw[v, u].astype(float)/64.
    fb = cam["fx"]*cam["baseline_mm"]
    close = abs(d-cam["d_cx"]-fb/ref) < max(1., .10*fb/ref)
    inside = (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1)
    samples = np.column_stack([x, y, d])
    near = inside & close
    need(near.sum() >= 48, "unverified_seed")
    n, dist, noise = p.pencil(samples[near], cam)
    need(noise < .40, "mixed_seed")
    rays = p.rays(samples[:, :2], cam)
    for _ in range(2):
        gate = max(.42, min(.65, 3.*noise))
        stable = abs(fb/dist*(rays@n)+cam["d_cx"]-d) < gate
        mask = np.zeros_like(raw, "u1")
        mask[v[stable], u[stable]] = 1
        grown = cv2.dilate(mask, np.ones((5, 5), "u1"))
        _, components = cv2.connectedComponents(grown)
        label = components[v, u]
        votes = np.bincount(label[stable & inside], minlength=1)
        need(max(votes) >= max(48, .5*near.sum()), "fragmented_seed")
        selected = stable & (label == votes.argmax())
        n, dist, noise = p.pencil(samples[selected], cam)
        need(noise < .35, "no_planar_consensus")
    need(selected.sum() >= 85 and np.ptp(x[selected]) >= 20.
         and np.ptp(y[selected]) >= 20., "small_surface")
    # Fit metric axes to the support. Depth remains that of the selected observations.
    rx = rays[selected]
    need(np.min(rx@n) > .1, "grazing_surface")
    xyz = rx*(dist/(rx@n))[:, None]
    basis = p.tangent(n)
    middle = np.median(xyz@basis, axis=0)
    center = dist*n+basis@middle
    scale = center[2]/cam["fx"]
    need(scale > 0., "behind_camera")
    xy = (xyz@basis-middle)/scale
    return Surface(n, dist, noise, center, basis, scale, xy, samples[selected])


def orient(data, cam, surface):
    """Measure two orthogonal edge directions in each eye after ray/plane intersection."""
    angles, weights = [], []
    for eye, image in enumerate(data[:2]):
        corners = surface.center+(surface.xy[::3]*surface.scale)@surface.basis.T
        uv = p.project(corners, cam, eye)
        x, y = np.maximum(0, np.floor(uv.min(0)).astype(int)-12)
        X, Y = np.minimum(image.shape[::-1], np.ceil(uv.max(0)).astype(int)+13)
        need(min(X-x, Y-y) >= 24, "unresolved_panel")
        segments = cv2.createLineSegmentDetector(cv2.LSD_REFINE_NONE).detect(image[y:Y, x:X])[0]
        need(segments is not None and len(segments) >= 3, "no_lines")
        rays = p.rays(segments.reshape(-1, 2)+[x, y], cam)
        rays[:, 0] += eye*cam["d_cx"]/cam["fx"]
        offset = surface.distance-eye*cam["baseline_mm"]*surface.normal[0]
        ratio = rays@surface.normal
        need(min(ratio) > .08, "grazing_lines")
        coords = (rays*(offset/ratio)[:, None])@surface.basis
        dx, dy = (coords[1::2]-coords[::2]).T
        phase = np.arctan2(dy, dx)
        length2 = dx*dx+dy*dy
        # Quadruple the angle so parallel and perpendicular strokes vote alike.
        theta = np.angle(np.sum(np.exp(4j*phase)*length2))/4.
        for _ in range(3):
            error = (phase-theta+np.pi/4.) % (np.pi/2.)-np.pi/4.
            w = length2/(1.+(error/.04)**2)
            need(w.sum() > .30*length2.sum(), "incoherent_lines")
            theta += np.average(error, weights=w)
        angles.append(theta)
        weights.append(w.sum())
    gap = (angles[0]-angles[1]+np.pi/4.) % (np.pi/2.)-np.pi/4.
    need(abs(gap) < .08, "different_axes")
    return p.rotate(angles[1]+gap*weights[0]/sum(weights))


def scan(data, cam, patch, rotation, lo, hi, axis, side, radius):
    other = 1-axis
    expected = (lo if side < 0 else hi)[axis]
    line = np.linspace(lo[other], hi[other], 63)[4:-4]
    t = expected+np.arange(-radius-3., radius+3.01, .5)
    chart = np.empty((len(line), len(t), 2))
    chart[:, :, axis] = t
    chart[:, :, other] = line[:, None]
    xyz = patch.center+patch.scale*chart@(patch.basis@rotation).T
    gradients = []
    for i, im in enumerate(data[:2]):
        uv = p.project(xyz, cam, i).astype("f")
        gray = cv2.remap(im, uv, None, cv2.INTER_LINEAR).astype("f")
        inside = ((uv[:, :, 0] >= 1.) & (uv[:, :, 0] < im.shape[1]-2.)
                  & (uv[:, :, 1] >= 1.) & (uv[:, :, 1] < im.shape[0]-2.))
        gradients.append((gray[:, 6:]-gray[:, :-6])*inside[:, 6:]*inside[:, :-6])
    a, b = gradients
    delta = np.sign(a)*np.minimum(abs(a), abs(b))*(a*b > 0.)
    coords = t[3:-3]
    quality = np.maximum.reduce([np.clip(delta*s/24., 0., 1.).mean(0) for s in (-1., 1.)])
    prior = coords-expected
    # Penalize a boundary inside the extent of the measured wall. A printed
    # stripe has stronger contrast but samples continue on the same plane.
    inner = np.maximum(-side*prior, 0.)
    rank = quality/(1.+(prior/radius)**2+(inner/4.)**2)
    peaks = field_edges.peak_list(rank, coords, (abs(prior) <= radius) & (quality > .18), 2., 4)
    need(peaks, "weak_optical_border")
    x, strength = peaks[0]
    need(len(peaks) < 2 or peaks[1][1] < .90*strength, "ambiguous_border")
    # Robust local line regression. Vertical edge position changes with
    # negative angle and horizontal edge position with positive angle.
    band = abs(coords-x) < 2.5
    weights = np.minimum(abs(delta[:, band]), 40.)**2
    mass = weights.sum(1)
    support = (mass > 42.)
    need(support.mean() >= .42 and np.ptp(line[support]) > .5*(hi[other]-lo[other]),
         "unpaired_border")
    location = weights[support]@coords[band]/mass[support]
    mid = .5*(hi[other]+lo[other])
    points = line[support]-mid
    weights = np.minimum(1., np.sqrt(mass[support])/30.)
    direction = np.column_stack([np.ones_like(points), points])
    w = weights.copy()
    for _ in range(3):
        params = np.linalg.solve((direction.T*w)@direction, (direction.T*w)@location)
        w = weights/np.hypot(1., (location-direction@params)/.7)
    distance = float(params[0])
    angle = float(params[1])*(1. if axis else -1.)
    return distance, angle, float(w.sum()*np.var(points)), float(strength)


def borders(data, cam, patch):
    rotation = orient(data, cam, patch)
    coords = patch.xy@rotation
    lo, hi = np.percentile(coords, [.8, 99.2], axis=0)
    need(min(hi-lo) >= 17., "short_surface")
    fit = [scan(data, cam, patch, rotation, lo, hi, axis, side, 18.)
           for axis, side in ((0, -1), (0, 1), (1, -1), (1, 1))]
    values, angles, w, score = np.asarray(fit).T
    need(abs(np.average(angles, weights=w)) < .05 and max(abs(angles)) < .10,
         "tilted_border")
    l, r, t, b = values
    need(min(r-l, b-t) >= 17., "crossed_border")
    outside = ((coords[:, 0] < l-2.5) | (coords[:, 0] > r+2.5) |
               (coords[:, 1] < t-2.5) | (coords[:, 1] > b+2.5))
    need(outside.mean() < .05, "continued_patch")
    plane = np.array([[l,t], [r,t], [r,b], [l,b]])
    return patch.center+patch.scale*plane@(patch.basis@rotation).T, score.tolist()


def observe(data, cam, seed):
    need(seed, "no_seed")
    data = tuple(np.ascontiguousarray(a) for a in data)
    patch = points(data, cam, seed)
    corners, scores = borders(data, cam, patch)
    l, r = [p.project(corners, cam, i) for i in (0, 1)]
    need(all(np.isfinite(a).all() and np.all(a >= 4.) and
             np.all(a < np.array(data[0].shape[::-1])-4.) for a in (l, r)), "clipped_panel")
    q, c = data[2:]
    face = dict(n=patch.normal, corners=corners, offset=patch.distance,
                sig=patch.error, scale=patch.scale)
    exterior = visible.exterior(face, cam, q, c)
    need(sum(side["farther"] > .25 for side in exterior) >= 2, "unknown_exterior")
    need(sum(side["inside"] > .20 for side in exterior) >= 3, "sparse_perimeter")
    need(max(side["continues"] for side in exterior) < .5, "printed_rectangle")
    ext = np.linalg.norm(corners[[1, 3]]-corners[0], axis=1)
    centroid = corners.mean(0)
    roi = np.r_[l.min(0), l.max(0)]
    xyz = centroid.tolist()
    surface = dict(found=True, method="paired_panel", xyz=xyz, range_mm=float(np.linalg.norm(centroid)),
                   roi=roi.tolist(), uv=p.project(centroid, cam).tolist())
    plane = dict(left=l.tolist(), right=r.tolist(), corners=corners.tolist(),
                 normal=patch.normal.tolist(), n=len(patch.samples), sigma_px=patch.error,
                 observed=ext.tolist(), xyz=xyz, exterior=exterior, contrast=scores,
                 proposal_iou=visible.correspondence(roi, seed), thickness_observed=False)
    return dict(surface=surface, plane=plane, reason="paired_panel", box=None, accuracy_verified=False)
