"""E97 dev only. Scalar contrast on the original refine support, no new fit.

Run from the repository root with a fresh short run name:
  python -B -X utf8 verification/v20_verify/q6_middle/audit.py middle01

All differences are upper minus lower. A midpoint here is a numerical
contrast, never a replacement depth sample. No grade, lookup by name,
image output, new model or change to release decisions.
"""
from pathlib import Path
from collections import Counter
import re
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'seat_rigid'))
import small_job

if __name__ == '__main__':
    small_job.start()  # Win64, one idle-priority core, 216 MiB job, before numpy.

import real_height as p
from real_height import cv2, d, need, np, read, save
from geometry_v11.joint import bundle, lines
from geometry_v11.optics import projective as pg
from geometry_v11 import panels
from udp_contest_v9 import reliable

CONTRASTS = ('time', 'tile', 'both', 'both_unchecked')
SATURATION = {'upright': .025, 'relevel': .02, 'six': 0., 'held': 0.}


def temporal(words, q, y, x):
    """Check native strong votes at every original inlier, in small blocks."""
    n = np.empty(len(y), dtype=np.int16)
    gap = np.empty(len(y), dtype=np.int32)
    witnessed = np.empty(len(y), dtype=bool)
    for begin in range(0, len(y), 4096):
        block = slice(begin, begin+4096)
        j, i = y[block], x[block]
        raw = np.stack([a[j, i] for a, _ in words])
        conf = np.stack([c[j, i] for _, c in words])
        strong = reliable(raw, conf) & ((conf & 192) == 192)
        raw = raw.astype(np.int32)
        ordered = np.sort(np.where(strong, raw, 65535), axis=0)
        count = strong.sum(0)
        need((count >= 3).all(), 'invalid_native_count')
        upper = ordered[count//2, np.arange(len(j))]
        lower = ordered[(count-1)//2, np.arange(len(j))]

        def stable(pick):
            hit = strong & (np.abs(raw-pick) <= 24)
            return (hit.sum(0) >= 3) & hit[:4].any(0) & hit[4:].any(0)

        need(np.array_equal(upper, q[j, i]) and stable(upper).all(), 'native_mismatch')
        n[block], gap[block], witnessed[block] = count, upper-lower, stable(lower)
    return n, gap, witnessed


def face(cam, pts, words, q, valid, data, k):
    """Mirror bundle.quantized_observations up to the *original* median.

    Check the selected rows exactly against the production routine before
    using either neighbour. Keep the 7x7 membership and plane fixed.
    """
    bit = lines.BITS[k]
    a, b = lines.BITS[lines.BITS != bit]
    p0 = data.index[k]
    quad = panels.project(pts, cam)[p0+np.array([0, a, a+b, b])]
    x0, y0 = np.maximum(0, np.floor(quad.min(0)).astype(int)-2)
    x1, y1 = np.minimum(q.shape[::-1], np.ceil(quad.max(0)).astype(int)+3)
    mask = np.zeros((y1-y0, x1-x0), 'u1')
    cv2.fillConvexPoly(mask, np.rint((quad-[x0, y0])*32).astype('i'), 1, shift=5)
    margin = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
    y, x = np.nonzero((margin >= min(9., max(5., .56*margin.max()))) &
                      valid[y0:y1, x0:x1])
    x, y = x+x0, y+y0
    orient = lines.basis(pts)[0][k]
    plane = (cam['fx']*cam['baseline_mm'])*orient/(orient@pts[p0])
    ray = panels.rays(np.c_[x, y], cam)
    measured = q[y, x].astype(np.float64)/64.-cam['d_cx']
    residual = measured-ray@plane
    good = (np.abs(residual) < 1.) & (measured > 0.)
    key = (y//7)*((q.shape[1]+6)//7)+x//7
    order = np.lexsort((residual, key))
    order = order[good[order]]
    _, start, length = np.unique(key[order], return_index=True, return_counts=True)
    keep = length >= 3
    start, length = start[keep], length[keep]
    hi = start+length//2
    lo = start+(length-1)//2
    native = data.ray[:, 3] == k
    need(len(hi) == data.counts[k] and
         np.array_equal(ray[order[hi]], data.ray[native, :3]) and
         np.array_equal(measured[order[hi]], data.code[native]), 'changed_native_tile')

    # The lower *word* must independently meet the original temporal vote
    # and plane gates. Failed alternatives leave the old residual unchanged.
    r, keys = residual[order], key[order]
    n, gap, ok = temporal(words, q, y[order], x[order])
    delta = gap/64.
    ok &= (np.abs(r-delta) < 1.) & (measured[order] > delta)
    spatial = r[hi]-r[lo]

    def rerank(drop):
        alt = r-drop
        ordered = alt[np.lexsort((alt, keys))]
        return r[hi]-ordered[hi], r[hi]-.5*(ordered[hi]+ordered[lo])

    # Re-rank inside the same tiles. Adding two mean gaps would count some
    # movements twice and miss a changed median address on a sloping face.
    t, both = rerank(.5*delta*ok)
    _, unchecked = rerank(.5*delta)
    effects = np.column_stack([t, .5*spatial, both, unchecked])
    need((effects >= 0.).all() and (both <= unchecked).all() and
         (both >= t).all() and (both >= .5*spatial).all(), 'order_violation')
    return n[hi], gap[hi], ok[hi], length, spatial, effects


def gaps(n, delta):
    """Include odd populations and ties in the denominator, zero gap each."""
    even = n % 2 == 0
    need((delta >= 0).all() and not delta[~even].any(), 'incorrect_pair')
    return dict(even=int(even.sum()), nonzero=int((delta > 0).sum()),
                mean=float(delta.mean()), p90=float(np.percentile(delta, 90)),
                maximum=float(delta.max()))


def inspect(cam, pts, words, q, valid, data, path):
    parts = [face(cam, pts, words, q, valid, data, k)
             for k, count in enumerate(data.counts) if count]
    n, gap, ok, size, spatial, shifts = (np.concatenate(a) for a in zip(*parts))
    need(len(n) == len(data.code) == sum(data.counts), 'changed_support')

    # A uniform dilation (1+e) about the left optical centre changes predicted
    # disparity d = fb/Z by -d*e. Project statistical contrasts onto this one
    # mode with frozen native IRLS weights at the original seed. No optical,
    # floor or motion terms: this is sensitivity, not a fitted correction or
    # a bound on any pipeline output. 'held' is hypothetical only.
    axis = data.ray[:, 3].astype(int)
    w = data.inverse_sigma**2
    mass = np.bincount(axis, weights=w, minlength=3)
    error = data.error(pts, cam)
    disp = data.code+error
    need((disp > 0.).all(), 'invalid_plane_prediction')
    w = w/(1.+mass[axis]*SATURATION[path]**2)/np.hypot(1., error/.18)
    pct = 100.*((w*disp)@shifts)/((w*disp)@disp)
    need(np.isfinite(pct).all(), 'invalid_sensitivity')
    return dict(path=path, tiles=len(n), faces=list(data.counts),
                time_gap_q6=dict(**gaps(n, gap), lower_blocked=int((~ok).sum())),
                tile_residual_gap_px=gaps(size, spatial),
                mean_drop_px=dict(zip(CONTRASTS, shifts.mean(0).tolist())),
                scale_pct=dict(zip(CONTRASTS, pct.tolist())))


def original(frames, cam):
    # Only the eight immutable exposures and calibration enter the original
    # estimator. Reproduce its INITIAL sampling window, not a crop chosen
    # after seeing either the reviewed model or the gaps.
    return from_initial(frames,cam,*p.tr.anchors(frames,dict(cam)))


def from_initial(frames, cam, initial, state, model):
    need(initial is not None and state is not None and state.chart.cam == cam and
         state.trace['floor_observed'] is True and state.zones is None and
         0. <= state.trace['motion'] <= 1., 'wrong_initial')
    review = state.proposal.get('review', {})
    path = review['path'] if review.get('applied') is True else 'held'
    need(path in SATURATION, 'unknown_path')
    pts = pg.Pose.read(initial.proposal['corners'], cam).points()
    q, valid = initial.evidence.observed
    try:
        data = bundle.quantized_observations(cam, pts, q, valid)
    except panels.Rejected as exc:
        need(path == 'held' and str(exc) == 'unsupported_volume', 'changed_native_support')
        return model, dict(path='unsupported', tiles=0)
    if path != 'held':
        need(tuple(review['checks']['tiles']) == data.counts, 'changed_tile_counts')
    words = tuple((f['disp_q'], f['conf']) for f in frames)
    return model, inspect(cam, pts, words, q, valid, data, path)


def summary(rows):
    # One vote per observation window, regardless of the number of pixels.
    if not rows:
        return dict(windows=0)
    total = sum(r['tiles'] for r in rows)
    out = dict(windows=len(rows), tiles=total)
    for key in ('time_gap_q6', 'tile_residual_gap_px'):
        out[key] = {k: sum(r[key][k] for r in rows) for k in ('even', 'nonzero')}
        out[key]['tile_mean'] = sum(r[key]['mean']*r['tiles'] for r in rows)/total
    out['time_gap_q6']['lower_blocked'] = sum(r['time_gap_q6']['lower_blocked'] for r in rows)
    for key in CONTRASTS:
        a = np.array([r['scale_pct'][key] for r in rows])
        out[key] = dict(scale_pct_p50_p90_max=np.percentile(a, [50, 90, 100]).tolist(),
                        linear_volume_pct_p50_p90_max=np.percentile(3*a, [50, 90, 100]).tolist(),
                        scale_ge_1pct=int((a >= 1.).sum()),
                        linear_volume_ge_1pct=int((3*a >= 1.).sum()))
    return out


def binding():
    return {**p.version(), **d.version(Path(small_job.__file__), Path(__file__).resolve())}


def isolated():
    need(p.ungraded() and 'score_center' not in sys.modules, 'grading_imported')
    return small_job.room()


def summarize(rows):
    count = dict(Counter(r['path'] for r in rows.values()))
    supported = [r for r in rows.values() if r['tiles']]
    applied = [r for r in supported if r['path'] != 'held']
    return dict(paths=count, all_supported=summary(supported), review_applied=summary(applied))


def run(label):
    need(re.fullmatch('[a-z][a-z0-9_]{0,20}', label), 'invalid_run')
    out = p.ROOT/'.sim_out/v20/q6_middle'/label
    need(out.resolve() == out and not (out/'diagnostic.json').exists(),
         'fresh_or_suspended_destination_required')
    need(not sys.flags.no_user_site and np.__version__ == '2.0.2' and
         p.native.connect(), 'wrong_worker')
    isolated()
    models, cam = p.reference()
    source = binding()
    setup = dict(kind='e97_dev_q6_middle_v1', reference=p.PRIOR, source=source,
                 scope='e97_dev', windows=27, expected_exposures=216,
                 development_only=True, authority=False, accuracy_verified=False,
                 board=False, blind=False, publishable=False, operator_confirmed=False,
                 support='first01 refine: exact cold seed, strong8 inliers, native 7x7 tiles',
                 shifts=list(CONTRASTS), contrast='upper minus midpoint at fixed membership',
                 guard='time and both require the lower word to pass temporal and plane gates',
                 unchecked='optimistic midpoint contrast ignoring lower-word vetoes only',
                 sensitivity='native-only frozen IRLS scale percent; linear volume = 3 x scale')
    out.mkdir(parents=True, exist_ok=True)
    if not (out/'start.json').exists():
        save(out/'start.json', setup)
    token = (out/'start.sha256').read_text('ascii').strip()
    need(read(out/'start.json', token) == setup, 'bad_setup')
    rows, parts = {}, []
    for i, (uid, frames) in enumerate(p.exposures(models, cam)):
        isolated()
        file = out/('case%02d.json' % i)
        prev = parts[-1] if parts else token
        if not file.exists():
            need(not any((out/('case%02d.json' % n)).exists() for n in range(i+1,27)),
                 'missing_prefix')
            if 'dims' in models[uid]:
                model, row = original(frames, cam)
                need(model == models[uid], 'changed_refine')
            else:
                need('reason' in models[uid], 'unknown_refusal')
                row = dict(path='refused', tiles=0)
            need(d.digest(frames)==uid, 'changed_observation')
            save(file,dict(key=uid,link=prev,row=row))
        stamp = file.with_suffix('.sha256').read_text('ascii').strip()
        part = read(file,stamp)
        need(part['key']==uid and part['link']==prev and
             (part['row']['path']=='refused')==('reason' in models[uid]),'bad_prefix')
        rows[uid] = part['row']
        parts.append(stamp)
        del frames
        isolated()
    need(len(rows) == 27 and set(rows) == set(models) and
         p.reference() == (models, cam) and binding() == source and
         read(out/'start.json', token) == setup, 'incomplete_or_changed')
    result = summarize(rows)
    report = dict(**setup, start_sha256=token, parts=parts, checked_exposures=8*len(rows),
                  rows=rows, summary=result, peak=isolated())
    seal = save(out/'diagnostic.json', report)
    need(read(out/'diagnostic.json', seal) == report, 'bad_seal')
    print('paths', result['paths'], 'peak', report['peak'])
    for name in ('all_supported', 'review_applied'):
        print(name, result[name])


if __name__ == '__main__':
    run(*sys.argv[1:])
