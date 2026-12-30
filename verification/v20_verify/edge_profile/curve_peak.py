"""Front-frame metric profiles. No camera packet, model ID, file or grade I/O.

A visit defines the origin at the front bottom midpoint and orthogonal axes
(up, printed-face right, inward). The vertical rear silhouette varies with
depth only. Its middle samples stay at fixed world heights. The front top
line varies with height only. For fixed poses and front span, the resulting
two-coordinate merit is separable. Do not treat a top fold as a rear rim.
"""
from dataclasses import dataclass
import numpy as np
from geometry_v11.joint import lines
from geometry_v11.panels import need
from geometry_v11.v20.partial_match import Private

# Fixed optical design. +/-8 px is the existing capture basin. Sample at
# approximately 1/8 px. A response must change by >=4 Y8 levels per pixel
# in three of four strips. Require a distinct maximum outside 1.5 px, an
# 8% relative margin, and <=1 px prediction error on each challenge.
MIN_SLOPE = 4.
RIVAL_PX = 1.5
MARGIN = .08
LIMIT_PX = 1.
HALF_STEPS = 64
FRACTION = np.linspace(.15, .85, 16)
NAMES = ('depth', 'height')


@dataclass(frozen=True, repr=False)
class Curve(Private):
    mm: np.ndarray            # native visit coordinates, increasing
    rate: float               # larger eye's reference normal px/mm
    response: np.ndarray      # [left early, right early, left late, right late, mm, strip]


def halves(frames):
    """Four detached Y8 means, never retain a slice of a raw frame."""
    need(len(frames) == 8, 'need_eight')
    result = []
    for group in (frames[:4], frames[4:]):
        for key in ('left', 'right'):
            a = np.zeros(group[0][key].shape, 'f')
            for f in group:
                a += f[key]
            result.append(a*.25)
    return tuple(result)


def edge(points, cam, name):
    faces = lines.facing(points, cam)
    need(faces[0, 2], 'front_not_visible')
    if name == 'height':
        return 1, 3
    need(name == 'depth' and faces[:, 1].sum() == 1, 'missing_side')
    start = 4 + 2*int(faces[1, 1])
    return start, start+1


def ends(view, name, mm):
    """The two endpoints that move. Canonical bits 1/2/4 are up/right/inward."""
    from geometry_v11.v20.partial_fit import COEFF
    initial = view.origin+(COEFF*view.init)@view.axes
    ids = list(edge(initial, view.chart.cam, name))
    axis = 2 if name == 'depth' else 0
    return initial[ids][None]+(np.asarray(mm)-view.init[axis])[:, None, None]*view.axes[axis]


def _project(view, name, mm):
    # [eyes, scan, endpoints, image coordinates]
    return lines.projection(ends(view, name, mm), view.chart.cam)


def _normal(segments):
    tangent = segments[..., 1, :]-segments[..., 0, :]
    size = np.linalg.norm(tangent, axis=-1)
    need(size.min() >= 16., 'short_segment')
    return tangent[..., ::-1]*[-1., 1.]/size[..., None]


def observe(view, images, name):
    """One observation, before selecting any cross-view correspondences.

    An anchor may already use both halves for enrollment and pose. Only
    the added edge profiles are separated into nomination and challenge.
    """
    need(not view.query and len(images) == 4, 'not_an_auxiliary')
    axis = 2 if name == 'depth' else 0
    center = view.init[axis]
    original = _project(view, name, [center])[..., 0, :, :]
    normal = _normal(original)
    diff = np.diff(_project(view, name, [center-.5, center+.5]), axis=1)[:, 0]
    sensitivity = np.sum(diff*normal[:, None], axis=2)
    need((sensitivity.min() > 0.) or (sensitivity.max() < 0.), 'unobservable_axis')
    rate = float(np.abs(sensitivity).max())
    radius = min(8./rate, .5*center)
    need(np.abs(sensitivity).min()*radius >= 2.*RIVAL_PX, 'insufficient_span')
    mm = np.linspace(center-radius, center+radius, 2*HALF_STEPS+1)
    uv = _project(view, name, mm)
    norm = _normal(uv)*np.sign(sensitivity[0, 0])
    # Keep the opposite parallel line distinct over the entire search.
    opposite = _project(view, name, [0.])[:, 0]
    sep = ((uv-opposite[:, None])*norm[:, :, None]).sum(-1)
    need(sep.min() >= 4., 'merged_lines')
    sites = uv[:, :, :1]+(uv[:, :, 1:]-uv[:, :, :1])*FRACTION[:, None]
    shifts = np.array([-1.5, -.5, .5, 1.5])[:, None]
    xy = sites[:, :, :, None]+norm[:, :, None, None, :]*shifts
    h, w = images[0].shape
    need(np.isfinite(xy).all() and (xy >= 0).all() and
         (xy < [w-1, h-1]).all(), 'clipped_scan')
    response = []
    for k, image in enumerate(images):
        need(image.shape == (h, w), 'changed_sensor')
        # Binomial-smoothed centered derivative. Preserve polarity to
        # challenge shadow/print switches across eyes and across time.
        v = lines.sample(image, xy[k % 2])
        slope = (v[:, :, 3]+v[:, :, 2]-v[:, :, 1]-v[:, :, 0])*.25
        response.append(np.median(slope.reshape(len(mm), 4, 4), axis=2))
    return Curve(mm, rate, np.asarray(response))


def capture(view, images):
    """Only small scalar curves survive this call, no pixel strips."""
    result = {}
    for name in NAMES:
        try:
            result[name] = observe(view, images, name)
        except ValueError as exc:
            result[name] = str(exc)[:64]
    return result


def _response(curve, fold):
    raw = curve.response[fold]
    # The third-largest signed response requires three independent bands
    # of the same polarity. Abs(median) alone admits two strong bands.
    sorted_bands = np.sort(raw, axis=1)
    return np.maximum(sorted_bands[:, 1], 0.)+np.minimum(sorted_bands[:, 2], 0.)


def _peak(train, fold):
    """Equal mass per visit. No grid limits or scores from a held-out view."""
    need(len(train) > 0, 'empty_training')
    lo = min(t.mm[0] for t in train)
    hi = max(t.mm[-1] for t in train)
    rate = max(t.rate for t in train)
    count = int(np.ceil((hi-lo)*rate*8.))+1
    need(3 <= count <= 4096, 'incompatible_domains')
    grid = np.linspace(lo, hi, count)
    merit = np.zeros(count)
    for item in train:
        amplitude = np.abs(_response(item, fold))
        need(amplitude.max() >= MIN_SLOPE, 'low_contrast')
        merit += np.interp(grid, item.mm, amplitude/amplitude.max(), left=0., right=0.)
    merit /= len(train)
    best = int(merit.argmax())
    mm = float(grid[best])
    need(all(min(mm-t.mm[0], t.mm[-1]-mm)*t.rate > RIVAL_PX for t in train), 'window_boundary')
    rivals = np.abs(grid-mm)*rate >= RIVAL_PX
    need(rivals.any(), 'no_rival_window')
    margin = float(merit[best]-merit[rivals].max())
    need(margin >= MARGIN, 'competing_peak')
    return mm, margin


def _verify(t, mm, fold, *, unique=False):
    # A held-out observation cannot move the predicted position. A unique
    # held-out peak is required when testing a left-out auxiliary alone.
    need(min(mm-t.mm[0], t.mm[-1]-mm)*t.rate > RIVAL_PX, 'outside_challenge')
    signal = _response(t, fold)
    level = float(np.interp(mm, t.mm, signal))
    need(abs(level) >= MIN_SLOPE and abs(level) >= .75*np.abs(signal).max(), 'weak_support')
    if unique:
        other, _ = _peak([t], fold)
        need(abs(other-mm)*t.rate <= LIMIT_PX, 'omitted_peak_mismatch')
    return np.sign(level)


def common(curves, audit):
    """First-half left nominates once. No post-challenge best-of selection."""
    need(len(curves) >= 2 and len(set(map(id, curves))) == len(curves), 'duplicate_or_single')
    for c in curves:
        need(c.mm.ndim == 1 and (np.diff(c.mm) > 0).all() and np.isfinite(c.mm).all()
             and np.isfinite(c.rate) and c.rate > 0. and c.response.shape == (4, len(c.mm), 4)
             and np.isfinite(c.response).all(), 'invalid_profile')
    audit.update(stage='nomination', visits=len(curves))
    mm, margin = _peak(curves, 0)
    sign = [_verify(c, mm, 0) for c in curves]
    rate = max(c.rate for c in curves)
    audit.update(stage='cross_eye_time', margin=margin, folds=0, drift_px=0.)
    for fold in (1, 2, 3):
        confirm, gap = _peak(curves, fold)
        delta = abs(confirm-mm)*rate
        need(delta <= LIMIT_PX, 'changed_peak')
        for t, polarity in zip(curves, sign, strict=True):
            need(_verify(t, mm, fold) == polarity, 'changed_polarity')
        audit.update(folds=fold, drift_px=max(audit['drift_px'], delta),
                     margin=min(audit['margin'], gap))
    audit.update(stage='leave_one_aux', omitted=0, loo_px=0.)
    for i, omitted in enumerate(curves):
        # Even for two visits: predict from the remaining one alone.
        others = curves[:i]+curves[i+1:]
        guess, _ = _peak(others, 0)
        for kept in others:
            _verify(kept, guess, 0)
        need(_verify(omitted, guess, 3, unique=True) == sign[i], 'omitted_polarity')
        difference = abs(guess-mm)*omitted.rate
        need(difference <= LIMIT_PX, 'leave_one_instability')
        audit.update(omitted=i+1, loo_px=max(audit['loo_px'], difference))
    audit.update(stage='verified', mm=mm)
    return mm
