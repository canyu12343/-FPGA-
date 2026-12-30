"""E97 development prediction only. From the project root on Win64:

  python -B -X utf8 verification/v20_verify/edge_profile/test_peak.py
  python -B -X utf8 verification/v20_verify/edge_profile/predict_edges.py edge01
  python -s -B -X utf8 verification/v20_verify/edge_profile/score_edges.py edge01 SHA256

Use a fresh label and pass the printed predictions.json digest to the last
command, never the start.json digest. An interrupted attempt can resume
from a matching start file. A full seal is never replaced or recomputed.
No new size is reported on a veto.
The two traversals reuse the same 216 pairs. Conditional on enrollment and
front registration, only the additional edge curves are cross-validated.
The profile arm falls back to the original refusal. The carry arm falls
back to the historical front_bundle if it made a candidate.
"""
from pathlib import Path
from collections import Counter
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/'seat_rigid'))
import small_job
if __name__ == '__main__':
    small_job.start()

sys.path.insert(0, str(HERE))
from receipts import (SCOPE, checks, d, history, native, np, partial, require, root,
                      sources, stream, ungraded, verify, write)
import geometry_trial as trial
from geometry_v11 import measure


def roll(prior, plan, maps, camera):
    # The registration driver uses an ordered serial map (no read-ahead)
    # around the unmodified E97 whitelist and packet validation.
    seen = set()
    for uid, frames, cam in stream.samples():
        ungraded()
        require(uid in prior and uid not in seen and camera == cam and
                len(frames) == 8 and d.digest(frames) == uid and
                not maps.flags.writeable and np.array_equal(plan.plan, maps.ravel()) and
                all(plan.check(f.tobytes()) == 0 for f in frames), 'different_exposure')
        seen.add(uid)
        yield uid, frames
        require(d.digest(frames) == uid, 'changed_pixels')
        del frames
        ungraded()
    require(seen == set(prior) and len(seen) == 27, 'incomplete_roll')


def enroll(prior, plan, maps, cam):
    gallery, keys, cache = [], [], {}
    for uid, frames in roll(prior, plan, maps, cam):
        old = prior[uid]
        if not old['attempted']:
            try:
                anchor = partial.enroll(frames, dict(cam), old['refine'])
            except measure.NUMERIC:
                anchor = None
            count = len(anchor.views) if anchor is not None else 0
            require(count == old['eligible'], 'changed_enrollment')
            if count:
                # Compute all curves before any query or support selection.
                # Keep detached print fields, sparse rays and profile values.
                cache.update(trial.prepare(anchor, frames))
                keys.append(uid)
                gallery.append(anchor)
        del frames
    require(len(keys) == 9 and len(cache) == sum(len(a.views) for a in gallery),
            'changed_gallery')
    return gallery, keys, cache


def attempt(frames, cam, gallery, keys, cache, prior):
    original, trace = partial.reconstruct(frames, dict(cam), gallery)
    slots = trace.get('support', [])
    refs = [keys[i] for i in slots]
    control = prior['front_bundle']
    require(trace['publishable'] is trace['identity_confirmed'] is False and
            trace['reason'] == prior['audit']['reason'] and refs == prior['witnesses'] and
            (original is not None) == ('dims' in control), 'changed_front_control')
    item = dict(control_reason=trace['reason'], witnesses=refs, negative_controls=[], trial=None)
    if original is None:
        return item
    require(np.allclose(original['corners'], control['corners'], rtol=0., atol=.001)
            and trace['held_rim']['edge'] == prior['audit']['held_rim']['edge']
            and trace['directions'] == prior['audit']['directions'], 'changed_front_geometry')
    retired = trace.get('retired', {}).get('slot')
    require((keys[retired] if retired is not None else None) ==
            prior['audit'].get('retired', {}).get('source'), 'changed_retirement')
    enrollment = gallery[slots[0]]
    unrelated = [entry for i, entry in enumerate(gallery) if i not in slots and i != retired]
    for alternative in ([enrollment, enrollment], unrelated):
        false, test = partial.reconstruct(frames, dict(cam), alternative)
        require(false is None, 'false_association')
        item['negative_controls'].append(test['reason'])
    require(item['negative_controls'] == ['duplicated_witness', 'insufficient_reciprocal_views'],
            'unverified_negatives')
    # Only fresh, already associated control successes reach the new code.
    # No archival key, prior result, score or target enters the estimator.
    result, audit = trial.propose(frames, dict(cam), gallery, cache, original, trace)
    shape = checks.shape(result if result is not None else dict(reason=audit['reason']), cam)
    item['trial'] = dict(model=shape, audit=checks.clean(audit))
    return item


def start_run(dest, source):
    header = dict(scope=SCOPE, source=source)
    if not dest.exists():
        dest.mkdir(parents=True, exist_ok=False)
        return write(dest/'start.json', header)
    # A partial file or a source change is never an invitation to replace
    # an earlier result. Recompute enrollment from the authorized roll,
    # then verify each saved query against that same roll in order.
    allowed = {'start'} | {'query%02d' % i for i in range(8)}
    require(dest.is_dir() and dest.resolve() == dest and all(
            f.is_file() and f.resolve() == f and f.stem in allowed and
            f.suffix in ('.json', '.sha256') and
            f.with_suffix('.json').is_file() and f.with_suffix('.sha256').is_file()
            for f in dest.iterdir()), 'fresh_run_required')
    token = (dest/'start.sha256').read_text('ascii').strip()
    require(history.sealed(dest/'start.json', token) == header, 'changed_setup')
    print('resume matching start', flush=True)
    return token


def main(label):
    require(not sys.flags.no_user_site and np.__version__ == '2.0.2' and
            d.cv2.__version__ == '4.10.0' and native.connect(), 'wrong_predict_environment')
    ungraded()
    dest = root(label)
    source = sources()
    cam, calibration_digest, prior = history.controls()
    plan, maps, camera = checks.setup()
    require(plan.digest == calibration_digest and camera == cam, 'wrong_calibration')
    token = start_run(dest, source)
    gallery, keys, cache = enroll(prior, plan, maps, cam)
    print('enrolled', len(keys), 'peak MiB', ungraded(), flush=True)
    queries, chain = {}, []
    for uid, frames in roll(prior, plan, maps, cam):
        if prior[uid]['attempted']:
            index = len(chain)
            path = dest/('query%02d.json' % index)
            previous = chain[-1] if chain else token
            if path.exists():
                digest = path.with_suffix('.sha256').read_text('ascii').strip()
                item = history.sealed(path, digest)
                require(item['link'] == previous and item['key'] == uid, 'wrong_prefix')
                result = item['value']
            else:
                require(not any((dest/('query%02d.json' % n)).exists()
                                for n in range(index+1, 8)), 'missing_prefix')
                result = attempt(frames, cam, gallery, keys, cache, prior[uid])
                require(d.digest(frames) == uid and sources() == source, 'changed_query')
                ungraded()
                digest = write(path, dict(link=previous, key=uid, value=result))
            chain.append(digest)
            queries[uid] = result
        del frames
    del gallery, cache
    require(history.controls() == (cam, calibration_digest, prior), 'changed_control_files')
    payload = dict(scope=SCOPE, source=source, start_sha256=token, checked_pairs_per_pass=[216, 216],
                   queries=queries, query_sha256=chain, peak_mib=ungraded())
    verify(payload, dest, cam, prior)
    ungraded()
    write(dest/'predictions.json', payload)
    trials = [v['trial']['audit'] for v in queries.values() if v['trial']]
    for name in ('depth', 'height'):
        print(name, Counter((a.get(name, {}).get('stage', 'not_reached'),
                             a.get(name, {}).get('reason')) for a in trials))
    print('trials', Counter((a['stage'], a['reason']) for a in trials),
          'peak MiB', payload['peak_mib'])


if __name__ == '__main__':
    main(*sys.argv[1:])
