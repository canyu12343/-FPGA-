"""Upper bound on alternative, directly linked second stops. Aggregate stdout only."""
from collections import Counter
from itertools import combinations
import json
from pathlib import Path
import sys

V = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(V/"printed_entry"))
import _runtime as budget

if __name__ == "__main__":
    if not sys.dont_write_bytecode or len(sys.argv) != 1:
        raise SystemExit("use python -B audit.py without arguments")
    budget.restrict()

from hashlib import sha256
from printed_entry import forecast
import numpy as np
from geometry_v11.panels import Rejected, need
from geometry_v11.quality import pose_advice as q
from geometry_v11.v20 import aimed, multiview as mv, tour
from geometry_v11.v20.first_view import printed

PIN = "32edc8ec8cd0386f795af6096f7471ecf3adb0039b61836c448b430a5dae808f"


def previous():
    # No replay of the old predictor. Reconcile its pinned graph with the
    # independently checked numerical boxes read by the first-view audit.
    path = budget.ROOT/".sim_out/v20/registration/first01/predictions.json"
    checked = list(forecast.records())
    payload = path.read_bytes()
    need(sha256(payload).hexdigest() == PIN == forecast.PIN, "wrong_graph")
    doc = json.loads(payload)
    visits = {}
    for (uid, row), (points, cam) in zip(doc["rows"].items(), checked, strict=True):
        if points is not None:
            need(np.array_equal(row["refine"]["corners"], points), "different_model")
            visits[uid] = points, forecast.shape(points, cam)
    graph = {uid: set() for uid in visits}
    for a, b in doc["fit"]["candidate_edges"]:
        need(a in graph and b in graph and a != b and a not in graph[b], "invalid_link")
        graph[a].add(b)
        graph[b].add(a)
    return checked, visits, graph, doc["camera"]


def ungraded():
    return not any(k.split(".")[-1].startswith(("grade", "score_")) for k in sys.modules)


class OneTurn:
    """Expose only one first command, preserving all possible future C commands."""
    def __init__(self, arc, leader):
        self.yaw, self.nearly, self.count = arc.yaw, arc.nearly, arc.count
        self.options = arc.options
        self.radius = int(leader.tolerance/q.STEP)
        self.width, self.gap, self.future = arc.routes(radius=self.radius)

    def routes(self, *, radius):
        width = np.zeros_like(self.width)
        # No fallback to +/-2 for one command if any +/-5 route existed.
        if radius == self.radius:
            width[self.index] = self.width[self.index]
        return width, self.gap, self.future.copy()


def commands(pts, shape, cam):
    # Use actual A only. A suggested repositioning is not a measured stop.
    leader = printed.plan(pts, cam, [shape])
    if leader is None:
        return []
    arc = tour.Arc(pts, cam, [shape])
    wall = printed._panels(pts, cam)
    arc.witness &= wall == wall[tour.ZERO]
    proxy = OneTurn(arc, leader)
    targets = []
    for i in np.flatnonzero(proxy.width):
        proxy.index = i
        target = aimed.choose(proxy)
        if target is not None:
            need(target.turn == tour.COMMANDS[i] and target.tolerance == leader.tolerance,
                      "different_policy")
            targets.append(target)
    need(leader in targets, "missing_original_command")
    return targets


def intervals(targets, shape):
    # Every target in this list accepts the same observed B. Keep the
    # union, never assign B to whichever extreme command makes a split.
    return (min(t.turn-t.tolerance for t in targets), max(t.turn+t.tolerance for t in targets),
            min(t.low for t in targets), max(t.high for t in targets), shape)


def overlap(a, b):
    # Closed signed turn AND folded bearing bands must be disjoint for a
    # new group. Include the near-square alias used in mv.distinct.
    def touch(l, h, p, q):
        return max(l, p) <= min(h, q)+2*aimed.EPS
    square = min(s.spans[0]/s.spans[1] for s in (a[4], b[4])) <= 1.+mv.MAX_SPREAD
    return (touch(*a[:2], *b[:2]) or touch(*a[2:4], *b[2:4])
            or (square and touch(*a[2:4], 90.-b[3], 90.-b[2])))


def groups(windows):
    # Transitive overlap joins chains; one exposure cannot vote twice.
    pending = set(range(len(windows)))
    components = []
    while pending:
        stack = [pending.pop()]
        batch = []
        while stack:
            i = stack.pop()
            batch.append(windows[i])
            joined = {j for j in pending if overlap(windows[i], windows[j])}
            pending -= joined
            stack.extend(joined)
        components.append(batch)
    return components


def count(stats, stage, parts):
    stats[stage+"_pairs"] += sum(map(len, parts))
    stats[stage+"_groups"] += len(parts)
    stats[stage+"_A"] += int(bool(parts))
    stats[stage+"_fork_A"] += int(len(parts) >= 2)
    # A stricter diagnostic only. Alternative B stops are not consecutive.
    stats[stage+"_fork_15deg_A"] += int(any(
        mv.distinct(a[4], b[4]) >= mv.MIN_SEPARATION
        for x, y in combinations(parts, 2) for a in x for b in y))


def run():
    budget.room()
    need(ungraded(), "grader_loaded")
    models, visits, graph, cam = previous()
    stats = Counter(rows=len(models), models=len(visits), missing=len(models)-len(visits),
                    directed_links=sum(map(len, graph.values())), legal_A=0, legal_commands=0)
    rejected = Counter()
    for uid, (a, sa) in visits.items():
        budget.room()
        try:
            targets = commands(a, sa, cam)
        except Rejected as exc:
            need(str(exc) in ("aim_outside", "aim_two_walls", "aim_support"), "bad_geometry")
            rejected[str(exc)] += 1
            continue
        if not targets:
            rejected["no_same_wall_route"] += 1
            continue
        stats["legal_A"] += 1
        stats["legal_commands"] += len(targets)
        arrivals = []
        for key in sorted(graph[uid]):
            b, sb = visits[key]
            hits = []
            for target in targets:
                try:
                    printed.check_arrival(a, b, cam, [sa], sb, target)
                except Rejected:
                    continue
                hits.append(target)
            if hits:
                # Replan C from the observed B, not the simulated landing.
                continued = printed.plan(b, cam, [sa, sb]) is not None
                arrivals.append((*intervals(hits, sb), continued))
        parts = groups(arrivals)
        count(stats, "arrived", parts)
        # Dropping a connecting observation must not create a new split.
        filtered = [[w for w in group if w[5]] for group in parts]
        count(stats, "replanned", [g for g in filtered if g])
    for stage in ("arrived", "replanned"):
        count(stats, stage, [])
    need(ungraded() and sum(rejected.values())+stats["legal_A"] == len(visits),
              "incomplete_audit")
    print(json.dumps(dict(counts=dict(stats), rejected_A=dict(rejected), peak=budget.peak(),
                          development_only=True, identity_confirmed=False, authorized=False),
                     sort_keys=True, allow_nan=False))


if __name__ == "__main__":
    run()
