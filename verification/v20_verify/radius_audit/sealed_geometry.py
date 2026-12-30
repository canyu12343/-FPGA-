"""Jacobian-only audit of two fixed, ungraded E97 prediction receipts.

This file has no general file, source selection or grading interface. It
passes only projection derivatives to the numerical observability audit.
Predicted corners cannot serve as independent observations of a radius.
"""
from hashlib import sha256
from itertools import combinations, product
import json
from pathlib import Path
import numpy as np
import tangent as t

ROOT = Path(__file__).resolve().parents[3]
# Same immutable pair as verification/v20_verify/edge_switch/coverage.py.
PINS = (
    ('v20/registration/first01/predictions.json',
     '32edc8ec8cd0386f795af6096f7471ecf3adb0039b61836c448b430a5dae808f'),
    ('v19/duel_action_pred_20261227_131551_242631.json',
     '8a96891c275d9aa1122640d0aca78935995a2137bf6cc3cca59d688746e8ebbf'),
)
PROBE_MM = 2.   # Design scale for a detectability count only. Never a prior.


def _sealed(which):
    name, expected = PINS[which]
    path = ROOT/'.sim_out'/name
    stamp = path.with_suffix('.sha256')
    t.need(path.resolve() == path and stamp.resolve() == stamp and
           path.stat().st_size <= 4*1024**2 and stamp.stat().st_size <= 128, 'unsafe_input')
    raw = path.read_bytes()
    t.need(sha256(raw).hexdigest() == expected == stamp.read_text('ascii').strip(), 'wrong_seal')
    item = json.loads(raw)
    t.need(item['development_only'] is True and
           item['blind'] is item['board'] is item['accuracy_verified'] is False,
           'unapproved_history')
    return item


def _validate(model, cam):
    t.need(model['accuracy_verified'] is False, 'verified_result_in_dev')
    p = np.asarray(model['corners'], float)
    box = t.pose(p)
    vertical = np.linalg.norm(p[1]-p[0])
    t.need(np.allclose(model['dims'], [max(box.span), min(box.span), vertical],
                       rtol=1.e-6, atol=.01) and np.allclose(model['xyz'], box.center),
           'invalid_model')
    for eye, name in enumerate(('left', 'right')):
        uv = ((p[:, :2]-[eye*cam['baseline_mm'], 0.])/p[:, 2:]*
              [cam['fx'], cam['fy']]+[cam['cx']-eye*cam['d_cx'], cam['cy']])
        t.need(np.allclose(uv, model[name], rtol=1.e-8, atol=1.e-6), 'invalid_projection')
    return box


def inputs():
    original = _sealed(1)
    t.need(original['type'] == 'duel_e97_v1' and original['route'] == 'action' and
           len(original['grid_digest']) == 64, 'not_e97')
    cam = original['camera']
    roster = {k: 'dims' in v['refine'] for k, v in original['rows'].items()}
    del original
    graph = _sealed(0)
    t.need(graph['kind'] == 'v20_photometric_registration' and
           graph['fit']['publishable'] is graph['operator_confirmed'] is False and
           graph['checked_exposures'] == 216 and graph['camera'] == cam and
           set(cam) == {'fx', 'fy', 'baseline_mm', 'cx', 'cy', 'd_cx'} and
           set(graph['rows']) == set(roster) and len(roster) == 27, 'wrong_roster')
    poses = {}
    for k, row in graph['rows'].items():
        model = row['refine']
        t.need(('dims' in model) == roster[k], 'changed_eligibility')
        if roster[k]:
            poses[k] = _validate(model, cam)
        else:
            t.need(bool(model['reason']), 'missing_refusal')
    links = graph['fit']['candidate_edges']
    pairs = {frozenset(pair) for pair in links}
    t.need(len(poses) == 19 and len(pairs) == len(links) == graph['fit']['pairs'] == 21
           and all(len(pair) == 2 and pair <= set(poses) for pair in pairs), 'wrong_graph')
    groups = [keys for keys in combinations(poses, 3)
              if all(frozenset(edge) in pairs for edge in combinations(keys, 2))]
    t.need(len(groups) == 14, 'changed_direct_triangles')
    return cam, poses, groups


def quantiles(values):
    a = list(values)
    return np.percentile(a, [10, 50, 90]).round(6).tolist() if a else []


def _capable(info):
    return bool(info['full_rank'] and info['min_radius_mm'] is not None and
                info['min_radius_mm'] < PROBE_MM)


def _geometry_summary(matrices, groups, room):
    # No winning axis permutation is stored. Horizontal sign reversals
    # cancel in support distances. Test both possible axis orders per
    # non-reference visit; include even registration-incompatible swaps.
    report = {}
    for case in t.CASES:
        room()
        solo = [t.bound([m], case) for m in matrices.values()]
        informative, full, possible, every, loo = [], 0, 0, 0, 0
        for group in groups:
            strengths, ranks, good, stable = [], [], [], []
            for swap_b, swap_c in product((False, True), repeat=2):
                blocks = []
                for uid, swap in zip(group, (False, swap_b, swap_c), strict=True):
                    m = matrices[uid]
                    if swap:
                        m = m.copy()
                        m[:, [1, 2]] = m[:, [2, 1]]
                    blocks.append(m)
                info = t.bound(blocks, case)
                strengths.append(info['px_per_mm'])
                ranks.append(info['full_rank'])
                good.append(_capable(info))
                stable.append(good[-1] and all(_capable(t.bound(blocks[:j]+blocks[j+1:], case))
                                                for j in range(3)))
            # Maximal detectability under unknown horizontal correspondence.
            # This is *not* a selected mapping, a measurement or a solution.
            informative.append(max(strengths))
            full += int(any(ranks))
            possible += int(any(good))
            every += int(all(good))
            loo += int(any(stable))
        report[case] = dict(single_finite=sum(q['min_radius_mm'] is not None for q in solo),
                            single_detect=sum(_capable(q) for q in solo),
                            tri_full_rank_possible=full, tri_detect_possible=possible,
                            tri_detect_all_maps=every, tri_detect_possible_all_loo=loo,
                            tri_no_radius_direction=sum(v == 0. for v in informative),
                            tri_best_px_per_mm_p10_p50_p90=quantiles(informative),
                            tri_best_finite_2sigma_mm_p10_p50_p90=quantiles(
                                2.*t.SIGMA_PX/x for x in informative if x > 0.))
    return report


def receipt_audit(room):
    room()
    cam, poses, groups = inputs()
    matrices = {key: t.design(t.rays(pose, cam)) for key, pose in poses.items()}
    # Conditional scale illustration: if only the shorter horizontal span
    # could move, how much could a hypothetical radius look like shortening?
    # No observed minus projected line errors are available here.
    apparent, peaks = [], []
    for key, box in poses.items():
        m = matrices[key]
        if not len(m):
            continue
        peaks.append(float(np.max(abs(m[:, 0]))*PROBE_MM))
        j = m[:, 1+int(np.argmin(box.span))]
        if np.linalg.norm(j) > t.TOL:
            apparent.append(float(-PROBE_MM*(j@m[:, 0])/(j@j)))
    result = _geometry_summary(matrices, groups, room)
    return dict(mode='conditional_design_only', independent_observations=0, radius_estimate=None,
                publishable=False, calibration_change=False, blind=False, measurements_changed=0,
                control_sha256=[s for _, s in PINS], modeled=len(matrices), refused=8, groups=27,
                direct_triangles=len(groups), unique_visits_in_triangles=len(set().union(*groups)),
                theoretical_lines=sum(map(len, matrices.values())), line_sigma_px=t.SIGMA_PX,
                hypothetical_probe_mm=PROBE_MM,
                predicted_peak_shift_px_p10_p50_p90=quantiles(peaks),
                conditional_shortening_mm_p10_p50_p90=quantiles(apparent),
                cases=result)
