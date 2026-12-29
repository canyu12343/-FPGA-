"""Pin every direct edge before testing any of its held third views."""
from collections import Counter
from dataclasses import dataclass
from itertools import combinations

import numpy as np

from pixel_warp import match, verify_cycle
from surface_metric import ARMS, SPREAD_LIMIT, ZERO, Refusal, estimate, need, score, spread_check


@dataclass(frozen=True, repr=False)
class Edge:
    mapping: tuple
    walls: tuple

    @property
    def patches(self):
        return tuple(wall.patch for wall in self.walls)


def edges(links, panels):
    """Never infer a new pair via a third box or rank pairs by metric gain."""
    graph, association = {}, Counter()
    for link in links:
        i, j = link.i, link.j
        need(i < j and (i, j) not in graph and sorted(link.mapping) == list(range(8)),
             "invalid_direct_link")
        measured = []
        for m in link.patches:
            need(tuple(link.mapping[k] for k in m.first) == m.second, "wrong_face_order")
            if ((m.first[0] ^ m.first[2]) & 1) == 0:
                association["roof_excluded"] += 1
                continue
            a, b = panels[i].get(m.first), panels[j].get(m.second)
            if a is None or b is None:
                association["no_native_wall"] += 1
                continue
            try:
                result = match(a, b, m.first, m.second)
            except Refusal as exc:
                association[str(exc)] += 1
                continue
            measured.append(result)
            association["accepted"] += 1
        graph[i, j] = Edge(link.mapping, tuple(measured))
    return graph, dict(association)


def _table(values):
    if not values:
        return None
    return np.round(np.percentile(np.asarray(values), [10, 50, 90], axis=0), 7).tolist()


def _freeze(edge, arm):
    # Retain the raw all-eight estimate for diagnostics even if a temporal
    # check fails. It never counts toward the strict held-improvement total.
    try:
        beta = estimate(edge.patches, arm)
    except Refusal as exc:
        return None, str(exc), None
    try:
        spread = spread_check(edge.patches, arm, beta)
    except Refusal as exc:
        return beta, str(exc), None
    state = "consistent" if spread <= SPREAD_LIMIT else "temporal_disagreement"
    return beta, state, spread


def _held(test, beta):
    before, after = [], []
    better = True
    for edge in test:
        need(edge.walls, "missing_test_edge")
        for part in range(3):
            base = score(edge.patches, ZERO, part)
            new = score(edge.patches, beta, part)
            if part == 0:
                before.append(base)
                after.append(new)
            better &= bool(new[0] < base[0] - 1.e-7 and new[1] <= base[1] + 1.e-7)
    return np.mean(before, axis=0), np.mean(after, axis=0), better


def compare(graph):
    """All direct triangles x three rotations. A rejected fold remains counted."""
    keys = sorted({v for edge in graph for v in edge})
    triples = [ijk for ijk in combinations(keys, 3)
               if all(pair in graph for pair in combinations(ijk, 2))]
    # Only the two endpoints of each edge are accessible to _freeze.
    frozen = {arm: {key: _freeze(edge, arm) for key, edge in graph.items()} for arm in ARMS}
    out = dict(direct_pairs=len(graph), measured_pairs=sum(bool(e.walls) for e in graph.values()),
               triangles=len(triples), rotations=3*len(triples),
               triangle_visits=len({i for ijk in triples for i in ijk}),
               quantiles=[10, 50, 90], spread_limit_px=SPREAD_LIMIT,
               units="100 * absolute log length ratio",
               score_order=["median_worst", "p90_worst", "median_isotropic", "median_shear"],
               arms={})
    for arm, fits in frozen.items():
        counts, cycle_status = Counter(), Counter()
        provisional, strict, winning_targets = [], [], set()
        all_won, repeated = 0, 0
        rotation_spreads = []
        for i, j, k in triples:
            ab, bc, ac = graph[i,j], graph[j,k], graph[i,k]
            signed = all(bc.mapping[ab.mapping[t]] == ac.mapping[t] for t in range(8))
            try:
                need(signed, "inconsistent_signed_cycle")
                need(ab.walls and bc.walls and ac.walls, "incomplete_measured_triangle")
                verify_cycle(ab.walls, bc.walls, ac.walls)
                cycle = "closed"
            except Refusal as exc:
                cycle = str(exc)
            cycle_status[cycle] += 1
            wins, passed = 0, []
            for training, test, held in (((i,j), (ac,bc), k),
                                         ((j,k), (ab,ac), i),
                                         ((i,k), (ab,bc), j)):
                beta, state, _ = fits[training]
                if beta is None:
                    counts["train_"+state] += 1
                    continue
                if cycle != "closed":
                    counts[cycle] += 1
                    continue
                try:
                    old, new, better = _held(test, beta)
                except Refusal as exc:
                    counts["test_"+str(exc)] += 1
                    continue
                provisional.append((old, new))
                if state != "consistent":
                    counts["train_"+state] += 1
                    continue
                strict.append((old, new))
                passed.append(beta)
                counts["improved" if better else "no_held_gain"] += 1
                if better:
                    wins += 1
                    winning_targets.add(held)
            all_won += int(wins == 3)
            if len(passed) == 3:
                difference = max(float(abs(a-b).sum()) for a, b in combinations(passed, 2))
                rotation_spreads.append(difference)
                repeated += int(wins == 3 and difference <= SPREAD_LIMIT)
        need(sum(counts.values()) == out["rotations"], "lost_fold")

        def comparisons(records):
            return dict(n=len(records), zero=_table([row[0] for row in records]),
                        candidate=_table([row[1] for row in records]),
                        paired_delta=_table([row[1]-row[0] for row in records]))

        out["arms"][arm] = dict(
            pair_fit=dict(Counter(reason for _, reason, _ in fits.values())),
            provisional_beta_px=_table([b for b, _, _ in fits.values() if b is not None]),
            consistent_beta_px=_table([b for b, state, _ in fits.values() if state=="consistent"]),
            half_spread_px=_table([s for _, _, s in fits.values() if s is not None]),
            pixel_cycles=dict(cycle_status), decisions=dict(counts),
            provisional_including_unstable=comparisons(provisional),
            held_after_train_checks=comparisons(strict),
            all_three_rotations_improved=all_won, different_targets_improved=len(winning_targets),
            fully_evaluated_triangles=len(rotation_spreads),
            rotation_spread_px=_table(rotation_spreads),
            all_improved_and_parameters_repeat=repeated)
    return out
