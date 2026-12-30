"""Only the sealed ungraded E97 geometry. No imagery, labels or device."""
from collections import Counter
import json
from time import perf_counter

if __package__:
    from . import _guard
else:
    import _guard
if __name__ == "__main__":
    _guard.restrict()

import numpy as np
from printed_entry import forecast as oracle
from geometry_v11.panels import need
from geometry_v11.joint.lines import projection
from geometry_v11.optics.projective import Pose
from geometry_v11.v20.first_view import printed, approach


def translated(points, cam, signed):
    """Independent plane projection from a bottom-edge basis in millimetres."""
    a = points[2]-points[0]
    a = a/np.linalg.norm(a)
    b = points[4]-points[0]
    b = b-(b@a)*a
    b = b/np.linalg.norm(b)
    mid = np.array([cam["baseline_mm"]/2., 0., 0.])
    base = points[::2].mean(0)-mid
    direction = (base@a)*a+(base@b)*b
    delta = signed*direction/np.linalg.norm(direction)
    target = points+delta
    need(np.isclose(np.linalg.norm(delta), abs(signed)) and
         np.sign(np.linalg.norm(base+delta)-np.linalg.norm(base)) == np.sign(signed),
         "not_ground_distance")
    for t in np.linspace(0., 1., 11):
        p = points+t*delta
        uv = projection(p, cam)
        disparity = uv[0, :, 0]-uv[1, :, 0]
        limit = [cam.get("width", 640)-8., cam.get("height", 480)-8.]
        need(np.min(p[:, 2]) > 60. and np.all((uv >= 8.) & (uv < limit))
             and np.all((disparity > 1.) & (disparity < 94.)), "translation_outside")
    return target


def verify(points, cam, cue):
    signed = cue["move_mm"]*(1 if cue["direction"] == "farther" else -1)
    counts = Counter()
    for offset in (0, -25, 25):
        _guard.room()
        p = translated(points, cam, signed+offset)
        sample = oracle.shape(p, cam)
        route, setup = printed.start(p, cam, sample)
        need(route in ("direct", "setup"), "unconfirmed_position")
        counts["sample_"+route] += 1
        for first, obs in oracle.formal_starts(p, cam, sample, setup):
            _guard.room()
            n = oracle.confirm(first, cam, obs)
            need(n > 0, "cannot_finish")
            counts["checked_A"] += 1
            counts["checked_B_with_C"] += n
    return counts


def run():
    counts = Counter()
    timings, moves, selected_ms = [], Counter(), {}
    for points, cam in oracle.records():
        _guard.room()
        counts["all"] += 1
        if points is None:
            counts["missing"] += 1
            continue
        points.flags.writeable = False
        current = oracle.shape(points, cam)
        initial, _ = printed.start(points, cam, current)
        counts[initial] += 1
        started = perf_counter()
        cue = approach.suggest(points, cam, current)
        ms = 1000.*(perf_counter()-started)
        if initial != "absent":
            need(cue is None, "replaced_existing_route")
            continue
        timings.append(ms)
        if cue:
            selected_ms[cue["direction"]] = round(ms, 3)
            counts[cue["direction"]] += 1
            counts.update(verify(points, cam, cue))
            moves[cue["direction"]+"_"+str(cue["move_mm"])+"_mm"] += 1
        else:
            counts["unresolved"] += 1
            pose = Pose.read(points, cam)
            mid, axis = approach._axis(pose, cam, current)
            options = approach._candidates(points, pose, cam, mid, axis)
            counts["after_screen" if options else "screened_out"] += 1
    need([counts[k] for k in ("all", "missing", "direct", "setup", "absent")] ==
         [27, 8, 5, 9, 5], "baseline_changed")
    need(len(timings) == counts["unresolved"]+counts["nearer"]+counts["farther"],
         "lost_trial")
    counts["initial_routes"] = counts["direct"]+counts["setup"]
    counts["projected_routes"] = counts["initial_routes"]+counts["nearer"]+counts["farther"]
    print(json.dumps(dict(counts=dict(counts), moves=dict(moves), selected_ms=selected_ms,
                          ms_p50_p95_max=np.round(np.percentile(timings, [50, 95, 100]), 3).tolist(),
                          peak=_guard.peak(), diagnostic_only=True, metric_authorized=False,
                          accuracy_verified=False), sort_keys=True))


if __name__ == "__main__":
    run()
