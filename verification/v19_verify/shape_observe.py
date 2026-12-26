"""Why are infinite supporting lines insufficient? Geometry only, no archive."""
from hashlib import sha256
from pathlib import Path

import dev_roll as d
import shape_model as fit
import shape_test as synthetic

np = d.np


def vector(pose):
    f, b = pose.cam["fx"], pose.cam["baseline_mm"]
    x, y, z = pose.center
    return f*np.r_[x-.5*b, y, pose.side, b]/z


def shifted(pose, mm):
    side = pose.side + np.array([mm, 0., 0.])
    xyz = pose.center + .5*mm*pose.axes[0]
    return fit.pg.Pose(xyz, pose.axes, side, pose.cam)


def report(pose):
    p = vector(pose)
    strokes = synthetic.records(pose)
    # A vertical line or a line along the bottom still passes through the
    # same 3D line as the height increases. Removing all top lines leaves a
    # genuine geometric null, not an issue of machine precision.
    walls = [s for s in strokes if s[0][0] & s[0][1] & 1 == 0]
    roof = [s for s in strokes if s not in walls]
    d.require(len(roof) >= 2, "unobservable test cap")
    f = pose.cam["fx"]
    n, z = pose.axes[0], pose.center[2]
    g = np.r_[(f*np.r_[n[:2]/2., 1., 0., 0., 0.]-n[2]*p*.5)/z, 0.]
    moved = shifted(pose, 10.)
    d.require(np.allclose(pose.points()[::2], moved.points()[::2]), "feet moved")
    result = {}
    for mode, observed in (("transitions_only", walls), ("one_top_line", walls+roof[:1]),
                           ("full", strokes)):
        planes = fit.Planes.from_edges(observed, pose.cam)
        _, residual, jac, _ = planes.linearize(pose.axes, 0., p)
        _, diff, _, _ = planes.linearize(pose.axes, 0., vector(moved))
        rank = int(np.linalg.matrix_rank(jac))
        effect = float(np.max(abs(diff-residual)))
        derivative = float(np.max(abs(jac@g)))
        if mode == "transitions_only":
            d.require(rank < 7 and max(derivative, effect) < 1.e-9, "wrong null direction")
        else:
            d.require(rank == 7 and min(derivative, effect) > 1.e-3, "cap not constrained")
        result[mode] = dict(rank=rank, response_px_per_mm=derivative, ten_mm_max_px=effect)
    before = fit.lines.projection(pose.points(), pose.cam)
    after = fit.lines.projection(moved.points(), pose.cam)
    upper = sorted({i for (i, j), _, _ in strokes if (i ^ j) == 1})
    # Distances are actual 2D motions of the finite top endpoints. Ordinary
    # point-to-infinite-line fitting throws this along-line information away.
    lengths = np.linalg.norm(after[:, np.add(upper, 1)]-before[:, np.add(upper, 1)], axis=-1)
    result["min_apex_motion_px"] = float(lengths.min())
    return result


def main():
    records = {}
    for z in (500., 1000., 2000., 3000.):
        for angle in (-32., 32.):
            pose = synthetic.scene(z, angle, 1, loc=.012*z)
            result = report(pose)
            records[f"{int(z)}_{int(angle)}"] = result
            print(round(z), round(angle), "ranks", *(v["rank"] for v in result.values()
                  if isinstance(v, dict)), "10 mm cap", round(result["min_apex_motion_px"], 3))
    d.save("shape_observe", dict(type="synthetic_rank_only", blind=False, hardware=False,
           sources={Path(p).name:sha256(Path(p).read_bytes()).hexdigest() for p in
                    (__file__, fit.__file__, synthetic.__file__)}, observations=records))


if __name__ == "__main__":
    main()
