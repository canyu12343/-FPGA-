"""Leave out whole connected components of the original print graph.

This diagnostic changes the scope of the fitted offset. Neither an edge's
old fitted offset nor its temporal success decides inclusion. A failed edge
still joins its endpoints for the split. No bridged matches are invented.
"""
from collections import Counter
from dataclasses import dataclass
from itertools import combinations

import numpy as np

from pixel_warp import verify_cycle
from round_robin import _table
from surface_metric import (ARMS, ZERO, SPREAD_LIMIT, Refusal, need, score,
                            _objective, _residual)


MIN_GROUPS = 3    # at least 2 training components, 1 disjoint test component


def components(pairs):
    """Undirected topology of ALL signed direct links, even unavailable ones."""
    neighbors = {}
    for a, b in pairs:
        need(a != b and b not in neighbors.get(a, ()), "invalid_direct_pair")
        neighbors.setdefault(a, set()).add(b)
        neighbors.setdefault(b, set()).add(a)
    result = []
    while neighbors:
        pending = {min(neighbors)}
        seen = set()
        while pending:
            vertex = pending.pop()
            seen.add(vertex)
            pending.update(neighbors.pop(vertex) - seen)
        result.append(frozenset(seen))
    return tuple(result)


def topology(pairs):
    groups = components(pairs)
    return dict(direct_pairs=len(pairs), linked_visits=sum(map(len, groups)),
                components=len(groups), component_sizes=sorted(map(len, groups)),
                min_components=MIN_GROUPS, spread_limit_px=SPREAD_LIMIT,
                independent_folds=False, holdout="whole_original_print_component")


def _consistent(links):
    # Check signed correspondence along every path. A missing native wall
    # may not cut a path or hide an inconsistent permutation.
    ids = tuple(range(8))
    adjacent = {}
    for (i, j), edge in links.items():
        need(i < j and tuple(sorted(edge.mapping)) == ids, "invalid_signed_link")
        reverse = tuple(edge.mapping.index(k) for k in ids)
        adjacent.setdefault(i, {})[j] = edge.mapping
        adjacent.setdefault(j, {})[i] = reverse
    pending = [min(adjacent)]
    paths = {pending[0]: ids}
    while pending:
        i = pending.pop()
        for j, mapping in adjacent[i].items():
            result = tuple(mapping[k] for k in paths[i])
            if j in paths:
                need(paths[j] == result, "inconsistent_signed_cycle")
            else:
                paths[j] = result
                pending.append(j)
    for i, j, k in combinations(sorted(adjacent), 3):
        tri = ((i, j), (j, k), (i, k))
        if all(p in links and links[p].walls for p in tri):
            verify_cycle(*(links[p].walls for p in tri))


@dataclass(frozen=True, repr=False)
class Group:
    poses: frozenset
    measured: frozenset
    links: tuple
    weights: np.ndarray

    @classmethod
    def build(cls, poses, graph):
        local = {p: edge for p, edge in sorted(graph.items()) if p[0] in poses}
        need(all(j in poses for i, j in local), "split_edge")
        _consistent(local)
        usable = [p for p, edge in local.items() if edge.walls]
        need(usable, "no_measured_component")
        degree = Counter(k for pair in usable for k in pair)
        # Each incident pose distributes its unit vote among its direct
        # measurements. Dense cliques and high-degree hubs get no bonus.
        weights = np.array([(1./degree[i]+1./degree[j])/len(degree) for i, j in usable])
        need(np.isclose(weights.sum(), 1.), "unbalanced_pose_weights")
        return cls(poses, frozenset(degree), tuple(local[p] for p in usable), weights)


def training(groups, held):
    others = tuple(g for k, g in enumerate(groups) if k != held)
    need(0 <= held < len(groups) and len(others) >= MIN_GROUPS-1, "too_few_training_components")
    need(all(a.poses.isdisjoint(b.poses) for a, b in combinations(groups, 2)), "shared_visit")
    need(sum(len(g.measured) for g in others) >= 4, "too_few_training_visits")
    return others


def weighted(groups):
    """One vote per component, then per active pose, edge, wall and site."""
    patches, votes = [], []
    need(len(groups) >= MIN_GROUPS-1, "too_few_training_components")
    for g in groups:
        for edge, w in zip(g.links, g.weights, strict=True):
            for p in edge.patches:
                patches.append(p)
                votes.append(np.full(len(p.xy), w/(len(groups)*len(edge.walls)*len(p.xy))))
    weights = np.concatenate(votes)
    need(abs(weights.sum()-1.) < 1.e-9, "unbalanced_components")
    return tuple(patches), weights


def _estimate(patches, weights, arm, part):
    """Same robust loss, bounds, observability test and line search as estimate.

    Only the immutable weight vector differs. Repeating samples to emulate
    rational weights could produce large allocations for irregular degrees.
    """
    need(arm in ARMS, "unknown_arm")
    dims = 1 if arm == "offset" else 2
    beta = np.zeros(2)
    residual = _residual(patches, beta, part)
    for _ in range(12):
        diff = []
        for v in np.eye(2)[:dims]*1.e-4:
            diff.append((_residual(patches, beta+v, part) -
                         _residual(patches, beta-v, part)).ravel()/2.e-4)
        jac = np.stack(diff, axis=1)
        w = weights/np.sqrt(1. + (residual**2).sum(1)/.02**2)
        jw = jac.T*np.repeat(w, 3)
        normal = jw @ jac
        values = np.linalg.eigvalsh(normal)
        need(values[0] >= .0025**2 and values[-1] <= 50.**2*values[0], "unobservable_field")
        step = np.linalg.solve(normal, -jw @ residual.ravel())
        if np.max(abs(step)) < 1.e-6:
            break
        old = _objective(residual, weights)
        for gain in (1., .5, .25, .125, .0625, .03125):
            trial = beta.copy()
            trial[:dims] += step*gain
            if abs(trial).sum() >= 1.:
                continue
            new = _residual(patches, trial, part)
            if _objective(new, weights) < old:
                beta, residual = trial, new
                break
        else:
            raise Refusal("offset_limit" if abs(beta[:dims]+step).sum() >= 1. else "unstable_fit")
    else:
        raise Refusal("no_convergence")
    need(np.isfinite(beta).all() and abs(beta).sum() < .999, "offset_limit")
    return beta


def _distance(estimates):
    return max(float(abs(a-b).sum()) for a, b in combinations(estimates, 2))


def freeze(groups, arm):
    """Only training evidence enters this function. A refusal is never scored."""
    patches, weights = weighted(groups)
    beta = spread = None
    try:
        beta = _estimate(patches, weights, arm, 0)
        need(all(score(e.patches, beta)[1] <= 10. for g in groups for e in g.links),
             "incompatible_print_geometry")
        halves = [_estimate(patches, weights, arm, part) for part in (1, 2)]
        spread = _distance([beta, *halves])
        need(spread <= SPREAD_LIMIT, "temporal_disagreement")
    except Refusal as exc:
        return beta, str(exc), spread
    return beta, "consistent", spread


def _held(group, beta):
    def improved(a, b):
        return bool(b[0] < a[0] - 1.e-7 and b[1] <= a[1] + 1.e-7)

    every = aggregate = True
    for part in range(3):
        base = np.stack([score(e.patches, ZERO, part) for e in group.links])
        trial = np.stack([score(e.patches, beta, part) for e in group.links])
        every &= all(improved(a, b) for a, b in zip(base, trial, strict=True))
        a, b = group.weights @ base, group.weights @ trial
        aggregate &= improved(a, b)
        if part == 0:
            old, new = a, b
    return old, new, aggregate, every


def _evaluate(groups, frozen):
    before, after, accepted, outcomes = [], [], [], Counter()
    for g, (beta, state, _) in zip(groups, frozen, strict=True):
        if state != "consistent":
            outcomes["train_"+state] += 1
            continue
        try:
            old, new, aggregate, every = _held(g, beta)
        except Refusal as exc:
            outcomes["test_"+str(exc)] += 1
            continue
        before.append(old)
        after.append(new)
        accepted.append(beta)
        decision = ("every_link_improved" if every else
                    "weighted_only" if aggregate else "no_held_gain")
        outcomes[decision] += 1
    need(sum(outcomes.values()) == len(groups), "lost_component")
    full = len(accepted) == len(groups)
    spread = _distance(accepted) if full else None
    passed = full and spread <= SPREAD_LIMIT and outcomes["every_link_improved"] == len(groups)
    return dict(decisions=dict(outcomes), strict_folds=len(accepted),
                provisional_beta_px=_table([v for v, _, _ in frozen if v is not None]),
                temporal_spread_px=_table([s for _, _, s in frozen if s is not None]),
                held_beta_px=_table(accepted), max_fold_difference_px=spread,
                paired=dict(zero=_table(before), candidate=_table(after),
                            delta=_table([new-old for new, old in zip(after, before, strict=True)])),
                all_measured_links_improved_and_repeat=bool(passed))


def compare(graph):
    report = topology(graph)
    report.update(measured_pairs=sum(bool(e.walls) for e in graph.values()), arms={},
                  score_order=["median_worst", "p90_worst", "median_isotropic", "median_shear"],
                  quantiles=[10, 50, 90], units="100 * absolute log length ratio")
    if report["components"] < MIN_GROUPS:
        return dict(report, stopped="too_few_components")
    groups, failed = [], Counter()
    for poses in components(graph):
        try:
            groups.append(Group.build(poses, graph))
        except Refusal as exc:
            failed[str(exc)] += 1
    report.update(usable_components=len(groups), rejected_components=dict(failed),
                  measured_visits=sum(len(g.measured) for g in groups))
    if failed:
        return dict(report, stopped="incomplete_component_evidence")
    cameras = {s.camera for g in groups for e in g.links for p in e.patches for s in (p.a, p.b)}
    need(len(cameras) == 1, "mixed_calibration")
    # Every fold is fixed before any held metric is evaluated. Do not
    # re-fit after seeing a better or worse held component or a failed fold.
    frozen = {arm: [freeze(training(groups, k), arm) for k in range(len(groups))]
              for arm in ARMS}
    report["arms"] = {arm: _evaluate(groups, fits) for arm, fits in frozen.items()}
    return report
