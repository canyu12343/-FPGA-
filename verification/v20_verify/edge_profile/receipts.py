"""Shared E97 history, output seals and structural validation. No grader imports."""
from hashlib import sha256
import json
from pathlib import Path
import re
import sys

HERE = Path(__file__).resolve().parent
V = HERE.parent
# small_job installs range_move/real_runtime and may insert center_ray first.
# Disambiguate the module named experiment before loading the E97 controls.
sys.path.insert(0, str(V/'partial_excess'))
import experiment as history
from experiment import checks, d, np, native, partial, stream, require
import landmark
import small_job
import real_runtime
import curve_peak as cp

require(Path(history.__file__).resolve() == V/'partial_excess/experiment.py' and
        Path(landmark.__file__).resolve() == V/'geometry/landmark.py', 'wrong_module')

ARMS = ('refine', 'front_bundle', 'profile', 'carry')
SCOPE = dict(kind='e97_dev_common_edge_profile_01', controls=history.SEALS,
             approved_dev=True, board=False, blind=False, publishable=False,
             operator_confirmed=False, accuracy_verified=False, authority=False,
             groups=27, unique_pairs=216, passes=2, arms=list(ARMS),
             train='per-visit fixed poses, first four left only',
             challenge='right early, left late, right late, omit each auxiliary',
             updates=['canonical_depth', 'height'], conditional_on_enrollment=True)


def root(label):
    require(re.fullmatch('[a-z][a-z0-9_]{0,20}', label), 'invalid_run_name')
    path = history.HOME/'edge_profile'/label
    require(path.resolve() == path, 'redirected_run')
    return path


def sources():
    paths = [Path(m.__file__).resolve() for m in
             (history, landmark, small_job, real_runtime, real_runtime.budget)]
    return {**history.source(), **d.version(*paths, *HERE.glob('*.py'))}


def ungraded():
    require(history.ungraded() and not any(name in sys.modules for name in
            ('score_edges', 'grade', 'grade_repeat', 'joint_score', 'score_center', 'landmark_score')),
            'grading_module_loaded')
    return small_job.room()


def write(path, data):
    tag = path.with_suffix('.sha256')
    require(path.resolve() == path and tag.resolve() == tag and
            not path.exists() and not tag.exists(), 'nonfresh_output')
    raw = json.dumps(data, sort_keys=True, separators=(',', ':'), allow_nan=False,
                     default=d.plain).encode('ascii')
    require(len(raw) < 2**20, 'oversized_record')
    seal = sha256(raw).hexdigest()
    with path.open('xb') as stream_out:
        stream_out.write(raw)
    with tag.open('x', encoding='ascii') as out:
        out.write(seal+'\n')
    require(history.sealed(path, seal) == data, 'record_mismatch')
    print(path.name, seal, flush=True)
    return seal


def _trial(item, prior, camera, n):
    audit, model = item['audit'], item['model']
    require(audit == checks.clean(audit) and audit['publishable'] is False and
            audit['accuracy_verified'] is audit['identity_confirmed'] is False and
            (audit['reason'] == 'ok') == ('dims' in model) and
            checks.shape(model, camera) == model, 'invalid_profile_output')
    if 'dims' not in model:
        require(model['reason'] == audit['reason'] and audit['stage'] != 'confirmed',
                'invalid_refusal')
        return
    require(n >= 2 and audit['stage'] == 'confirmed' and
            0. <= audit['shift_px'] <= 3. and 0. <= audit['line_px'] <= cp.LIMIT_PX and
            0. <= audit['sensitivity'] <= .002 and audit['texture'] > .55 and
            audit['min_direct_tracks'] >= 8 and len(audit['rims']) == 3 and
            len(audit['views']) == n+1, 'unsupported_profile')
    sides = cp.lines.basis(np.asarray(model['corners']))[1]
    for key, axis in (('depth', 2), ('height', 0)):
        a = audit[key]
        require(a['stage'] == 'verified' and a['reason'] == 'ok' and
                a['visits'] == a['omitted'] == n and a['folds'] == 3 and
                cp.MARGIN <= a['margin'] <= 1. and
                0. <= a['drift_px'] <= cp.LIMIT_PX and 0. <= a['loo_px'] <= cp.LIMIT_PX and
                abs(a['mm']-sides[axis]) < 1.e-6, 'incorrect_common_profile')
    for rim in audit['rims']:
        require(rim['edge'] == prior['audit']['held_rim']['edge'] and
                rim['samples'] >= 8 and 0. <= rim['error_px'] < 1.5, 'changed_query_rim')
    for view in audit['views']:
        require(0. <= view['shift_px'] <= 8. and 0. <= view['edge_px'] < .92 and
                min(view['median_q6_px']) >= 0. and max(view['median_q6_px']) < .32,
                'invalid_support')
    mass, sigma = np.asarray(audit['contributions']), np.asarray(audit['relative_sigma'])
    require(mass.shape == (n+1,) and mass[0] == 0. and (mass >= 0.).all() and
            abs(mass.sum()-1.) < 1.e-8 and (mass > .02).sum() >= 2 and
            sigma.shape == (3,) and ((sigma > 0.) & (sigma < .08)).all(), 'weak_geometry')


def verify(data, directory, camera, prior):
    title = dict(scope=SCOPE, source=sources())
    require(data['scope'] == SCOPE and data['source'] == title['source'] and
            history.sealed(directory/'start.json', data['start_sha256']) == title and
            data['checked_pairs_per_pass'] == [216, 216], 'changed_program_or_scope')
    trials = data['queries']
    chain = data['query_sha256']
    require(len(chain) == len(set(chain)) == 8, 'bad_chain_length')
    previous = data['start_sha256']
    seen = set()
    for i, digest in enumerate(chain):
        entry = history.sealed(directory/('query%02d.json' % i), digest)
        key = entry['key']
        require(key in trials and key not in seen and entry['link'] == previous
                and entry['value'] == trials[key], 'changed_query_chain')
        seen.add(key)
        previous = digest
    require(seen == set(trials), 'incomplete_query_chain')
    require(set(trials) == {k for k, r in prior.items() if r['attempted']} and
            len(trials) == 8 and len(prior) == 27 and
            sum('dims' in prior[k]['front_bundle'] for k in trials) == 2, 'not_fixed_roll')
    rows = {}
    for uid, old in prior.items():
        base, front = old['refine'], old['front_bundle']
        row = dict(refine=base, front_bundle=front, profile=base, carry=base)
        if old['attempted']:
            saved = trials[uid]
            refs = saved['witnesses']
            require(refs == old['witnesses'] and uid not in refs and len(refs) == len(set(refs))
                    and all(prior[k]['eligible'] > 0 for k in refs)
                    and saved['control_reason'] == old['audit']['reason'], 'changed_witnesses')
            if 'dims' not in front:
                require(not refs and saved['trial'] is None and not saved['negative_controls'],
                        'created_new_association')
            else:
                require(len(refs) >= 2 and saved['negative_controls'] ==
                        ['duplicated_witness', 'insufficient_reciprocal_views'], 'missing_negatives')
                trial = saved['trial']
                _trial(trial, old, camera, len(refs))
                row['carry'] = front
                model = trial['model']
                if 'dims' in model:
                    require(all(not np.allclose(model['dims'], prior[k]['refine']['dims'],
                                                rtol=1.e-9, atol=1.e-8) for k in refs),
                            'copied_witness_size')
                    row['carry'] = row['profile'] = model
        else:
            require(front == base, 'replaced_model')
        rows[uid] = row
    return rows
