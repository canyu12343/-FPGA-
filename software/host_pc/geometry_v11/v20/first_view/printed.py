"""Pre-position a printed carton before recording any of the three visits.

The two labelled walls may change during setup. They must then be the
same at A, B and C. Every allowed B landing has its own robust C command.
This module emits the existing advisory schema, never evidence of identity,
accepted dimensions or an instruction to skip the actual-pose checks.
"""
from copy import copy

import numpy as np

from ...optics.projective import Pose
from ...panels import need, Rejected
from ...quality import pose_advice as q
from .. import aimed, first_view, multiview as mv, tour, vantage


L, Z = q.LIMIT, tour.ZERO
GAP = mv.MIN_SEPARATION + aimed.EPS
TOLERANCES = (q.TOLERANCE, aimed.FINE_DEG)


def _panels(corners, cam):
    """Each bit distinguishes the two opposite walls of one physical axis.

    Arc.witness already requires agreement of both eyes on both walls.
    Only compare these codes inside the *same* rotation sweep.
    """
    pose = Pose.read(corners, cam)
    mid = np.array([.5*cam["baseline_mm"], 0., 0.])
    side = tour._rotation(pose)[:, 1:, :] @ (pose.center-mid)
    return (side[:, 0] > 0).astype("u1") + 2*(side[:, 1] > 0).astype("u1")


def plan(corners, cam, previous):
    """Like aimed.plan at actual A or B, restricted to the two current walls.

    Caller still owns session, exposure and signed arrival checks. No
    predicted B location survives the real measurement at B.
    """
    need(len(previous) in (1, 2), "invalid_visit_count")
    aimed.check_view(corners, cam, previous[-1])
    arc = tour.Arc(corners, cam, previous)
    side = _panels(corners, cam)
    arc.witness &= side == side[Z]
    return aimed.choose(arc)


def check_arrival(before, after, cam, previous, shape, target):
    """Check one measured A->B or B->C leg, never just the two endpoints.

    The service checks exposure provenance and the operator's declaration.
    This additional geometric check cannot exclude a half-turn alias or
    prove an appearance link. A failed leg must invalidate this comparison.
    """
    need(len(previous) in (1, 2) and isinstance(target, aimed.Target), "invalid_visit_count")
    mv.novelty(previous, shape)
    target.check(before, after, shape, cam)
    aimed.check_view(before, cam, previous[-1])
    aimed.check_view(after, cam, shape)
    theta = np.deg2rad(aimed.delta(before, after, cam))
    mid = np.array([.5*cam["baseline_mm"], 0., 0.])

    def walls(p):
        # Use normals pointing away from the midpoint. A corner numbering
        # flip changes both signs and cancels, unlike a physical wall swap.
        axes = p.axes[1:]
        return axes*np.sign(axes @ (p.center-mid))[:, None]

    a, b = Pose.read(before, cam), Pose.read(after, cam)
    u = walls(a)
    predicted = u*np.cos(theta)+np.cross(a.axes[0], u)*np.sin(theta)
    match = predicted @ walls(b).T
    # A near-square base can exchange names. Use geometric agreement with
    # the measured short rotation, never the two opaque corner identifiers.
    pair = abs(match).argmax(axis=1)
    need(pair[0] != pair[1] and np.all(match[np.arange(2), pair] >
                                     abs(match[np.arange(2), 1-pair])), "changed_panels")


def _sweep(arc, side):
    """The original setup table wraps C positions beyond +/-130 degrees.

    Its 180-degree geometry substitution flips BOTH base labels. Failing to
    undo the flip would misidentify an opposite pair as the original walls.
    Check each leg, so an A -> different B -> original C never qualifies.
    """
    sources, yaw, end, ok = first_view._sweep(arc)
    step = np.arange(-Z-L, Z+L+1)
    wrap = np.where(step < -Z, 1, np.where(step > Z, -1, 0))
    rows = Z + step + wrap*int(180/q.STEP)
    labels = side[rows] ^ np.where(wrap == 0, 0, 3).astype("u1")
    ok &= labels[end] == side[sources, None]
    return sources, yaw, end, ok, arc.width[rows]


def _worst(values, radius, steps):
    # Reuse the extrema of two shorter, possibly overlapping intervals.
    # With a 21-cell hand tolerance this uses five vectorized minima and
    # keeps the exact closed interval, including both end points.
    width, target = 1, 2*radius+1
    low = values
    while width < target:
        hop = min(width, target-width)
        low = np.minimum(low[..., :-hop], low[..., hop:])
        width += hop
    return low[..., L+steps-radius]


def _third(sources, yaw, end, width, first, radius, steps):
    """Best admissible C width for each A and each individual B landing.

    For a B->C command, a qualifying A bearing is in a prefix or suffix
    of sorted A bearings, outside C's entire interval by GAP. Accumulate
    the best width at each breakpoint. No A x B x command tensor.
    """
    a = sources[first]
    bearings = yaw[a+L]
    order = bearings.argsort()
    sorted_a = bearings[order]
    c = sources[:, None]+L+steps
    windows = np.lib.stride_tricks.sliding_window_view(yaw, 2*radius+1)
    low = windows.min(axis=1)[c-radius]
    high = windows.max(axis=1)[c-radius]
    valid_width = _worst(width, radius, steps)
    # Only the original command's *whole* landing interval is eligible.
    left = np.searchsorted(sorted_a, low-GAP, side="right")
    right = np.searchsorted(sorted_a, high+GAP, side="left")
    prefix = np.zeros((2*Z+1, len(a)+1))
    suffix = np.zeros_like(prefix)
    np.maximum.at(prefix, (sources[:, None], left), valid_width)
    np.maximum.at(suffix, (sources[:, None], right), valid_width)
    x = prefix[:, ::-1]
    np.maximum.accumulate(x, axis=1, out=x)
    np.maximum.accumulate(suffix, axis=1, out=suffix)
    b = end[first]-L
    at = order.argsort()[:, None]
    return np.maximum(prefix[b, at+1], suffix[b, at])


def _openings(arc, side):
    """Guaranteed narrower aperture across A, B and C, or zero if absent.

    The deployed chooser first tries +/-5 degrees at A and again at B.
    When A requires +/-2, B may still prefer a wider hand tolerance. Bound
    the resulting aperture under that replanning, including tied B choices.
    """
    sources, yaw, end, ok, aperture = _sweep(arc, side)
    first = np.abs(sources-Z) <= L
    score = np.zeros(2*L+1)
    if not first.any():
        return score
    width = np.where(ok, aperture[end], 0.)
    second = width[first]
    best = np.zeros(len(second))
    broad = np.zeros_like(second)
    for tolerance in TOLERANCES:
        radius = int(tolerance/q.STEP)
        steps = tour.DELTA
        if arc.nearly:
            steps = steps[np.abs(tour.COMMANDS)+tolerance < 25]
        if not len(steps):
            continue
        third = _third(sources, yaw, end, width, first, radius, steps)
        primary = _worst(np.minimum(second, third), radius, steps)
        peak = primary.max(1)
        if tolerance == q.TOLERANCE:
            broad = third
            best = peak
        else:
            # For a particular actual B, the controller always takes the
            # broad C route if available. Do not promise a finer C route.
            actual = np.where(broad > 0., broad, third)
            lower = _worst(np.minimum(second, actual), radius, steps)
            ties = np.where(primary == peak[:, None], lower, np.inf).min(1)
            best = np.where(best > 0., best, np.where(peak > 0., ties, 0.))
    a = sources[first]
    score[a-Z+L] = np.minimum(arc.width[a], best)
    return np.where(arc.direct, score, 0.)


def suggest(corners, cam, shape):
    """Same input and advisory result as first_view.suggest.

    Ask for setup before A if the current measured pose has no complete
    same-wall route. Setup does not count as a visit or issue a token.
    """
    arc = tour.Arc(corners, cam, [shape])
    return _setup(arc, _panels(corners, cam))


def _setup(arc, side):
    score = _openings(arc, side)
    for tolerance in TOLERANCES:
        commands = first_view.SETUP
        if arc.nearly:
            commands = commands[np.abs(commands)+tolerance < 25]
        radius = int(tolerance/q.STEP)
        offsets = np.rint(commands/q.STEP).astype(int)
        guarantee = _worst(score, radius, offsets)
        choice = np.flatnonzero(guarantee)
        if not len(choice):
            continue
        land = Z+offsets[choice, None]+np.arange(-radius, radius+1)
        width = arc.width[land].min(1)
        i = max(range(len(choice)), key=lambda k: (
            guarantee[choice[k]], width[k], -abs(commands[choice[k]]), commands[choice[k]]))
        turn = int(commands[choice[i]])
        path = arc.yaw[land[i]]
        need(np.ptp(path) > aimed.EPS and np.ptp(path) <= 2*tolerance+aimed.EPS,
             "invalid_setup_band")
        return dict(away="right" if turn > 0 else "left", angle_deg=abs(turn),
                    stop_deg=[float(path.min()), float(path.max())],
                    min_face_px=int(width[i]), tolerance_deg=tolerance,
                    first_unrecorded=True, future_turns=2, simulated=True,
                    support_checked=True, feedback_required=True, accuracy_verified=False)
    return None


def _possible_setup(arc, side):
    """Existence only for a hypothetical translation, never a turn cue.

    Every broad interval contains the corresponding fine interval. Thus
    finding any complete route needs only the fine command table. At B
    the entire C band must stay on one side of A's excluded bearing (each
    sample moves by at most half a degree). Keep the two limiting bearings
    per B. This preserves the same-wall and two-eye checks from _sweep.
    """
    sources, yaw, end, ok, _ = _sweep(arc, side)
    if not len(sources):
        return False
    radius = first_view.FINE
    commands = tour.DELTA
    starts = first_view.SETUP
    if arc.nearly:
        commands = commands[np.abs(tour.COMMANDS)+aimed.FINE_DEG < 25]
        starts = starts[np.abs(starts)+aimed.FINE_DEG < 25]
    allowed = _worst(ok, radius, commands)
    ext = np.lib.stride_tricks.sliding_window_view(yaw, 2*radius+1)
    at = sources[:, None]+L+commands-radius
    # Preserve the direction of each comparison, even at a floating
    # point boundary, exactly as _third's two searchsorted calls.
    left = np.full(2*Z+1, -np.inf)
    right = np.full(2*Z+1, np.inf)
    left[sources] = np.where(allowed, ext.min(1)[at]-GAP, -np.inf).max(1)
    right[sources] = np.where(allowed, ext.max(1)[at]+GAP, np.inf).min(1)
    first = np.abs(sources-Z) <= L
    a, b = sources[first], end[first]-L
    reference = yaw[a+L, None]
    final = (reference <= left[b]) | (reference >= right[b])
    feasible = np.zeros(2*L+1, bool)
    feasible[a-Z+L] = _worst(ok[first] & final, radius, commands).any(1)
    offsets = np.rint(starts/q.STEP).astype(int)
    return bool(_worst(feasible & arc.direct, radius, offsets).any())


def _checked_arc(corners, cam, shape):
    """Read-only preview decision. A direct route still needs a new first burst.

    'absent' means no printed setup is promised. It cannot certify a retry
    or authorize a change to the ordinary measurement's decision.
    """
    # Use one projection sweep for this pose. The direct route restricts
    # wall identity at the current stop; the setup route is allowed to
    # change walls before the first observation. Never mutate the shared
    # sweep or carry it to a subsequent physical observation.
    arc = tour.Arc(corners, cam, [shape])
    side = _panels(corners, cam)
    try:
        # Arc just ran the exact sweep used by aimed.check_view. Reuse
        # its checks at zero motion, but still run the support test on the
        # actual corners, never the approximate projected support mask.
        need(arc.home_visible, "aim_outside")
        need(arc.home_span >= q.MIN_SPAN, "aim_two_walls")
        need(vantage.report(corners, cam)["sufficient"], "aim_support")
        here = copy(arc)
        here.witness = arc.witness & (side == side[Z])
        direct = aimed.choose(here)
    except Rejected as exc:
        if str(exc) not in ("aim_outside", "aim_two_walls", "aim_support"):
            raise
        direct = None
    return arc, side, direct


def possible(corners, cam, shape):
    """Test a projected position. No suggested angle or measured stop."""
    arc, side, direct = _checked_arc(corners, cam, shape)
    return direct is not None or _possible_setup(arc, side)


def start(corners, cam, shape):
    """Plan once on a measured pose. All resulting cues are advisory."""
    arc, side, direct = _checked_arc(corners, cam, shape)
    if direct is not None:
        return "direct", None
    cue = _setup(arc, side)
    return ("setup" if cue else "absent"), cue
