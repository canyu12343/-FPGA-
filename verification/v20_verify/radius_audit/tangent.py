"""Local, signed normal displacements of vertical silhouette tangents.

No image I/O or identities. Each visit contributes at most one scalar per
outside vertical line and eye, evaluated at its mid-height. A nuisance pose
has two in-plane translations and one yaw. This is local observability of
a particular contour measurement, not of the entire reconstruction.
"""
from dataclasses import dataclass
import numpy as np

SIGMA_PX = .5
TOL = 1.e-10


def need(value, why):
    if not value:
        raise ValueError(why)


@dataclass(frozen=True)
class Pose:
    center: np.ndarray
    axes: np.ndarray      # up, horizontal axis A, horizontal axis B
    span: np.ndarray      # full horizontal spans, never sorted


@dataclass(frozen=True)
class Row:
    eye: int
    signs: tuple
    point: np.ndarray     # nominal mid-height silhouette contact, XYZ
    normal: np.ndarray    # outward image-plane unit normal
    derivative: np.ndarray


def pose(corners):
    """Validate and normalize a nominal sharp cuboid, preserving axis order."""
    p = np.asarray(corners, float)
    need(p.shape == (8, 3) and np.isfinite(p).all() and p[:, 2].min() > 0., 'bad_vertices')
    edges = p[[1, 2, 4]]-p[0]
    length = np.linalg.norm(edges, axis=1)
    need(length.min() > 0., 'empty_box')
    rows = edges/length[:, None]
    bits = (np.arange(8)[:, None] & [1, 2, 4]) != 0
    need(np.max(abs(p-(p[0]+bits@edges))) < .01 and
         np.max(abs(rows@rows.T-np.eye(3))) < 1.e-5, 'not_rectangular')
    g, u, v = rows
    u = u-g*(u@g)
    u /= np.linalg.norm(u)
    horizontal = np.cross(g, u)
    axes = np.stack([g, u, horizontal*np.sign(horizontal@v)])
    return Pose(p.mean(0), axes, length[1:])


def rays(box, camera):
    """Jacobian columns in order r, A, B, constant outward pixel bias,
    right principal-point shift, translation A, translation B, yaw (rad).
    """
    g, u, v = box.axes
    horizontal = box.axes[1:]
    focus = np.array([camera['fx'], camera['fy']])
    need((focus > 0.).all() and camera['baseline_mm'] > 0., 'invalid_camera')
    rows = []
    for eye in (0, 1):
        optical = np.array([eye*camera['baseline_mm'], 0., 0.])
        observer = horizontal@(optical-box.center)
        for sx, sy in ((-1, -1), (-1, 1), (1, -1), (1, 1)):
            signs = np.array([sx, sy])
            # Exactly one facing wall: a silhouette, neither an inside fold
            # nor a hidden corner. A grazing wall does not count as facing.
            if np.count_nonzero(signs*observer > box.span*.5) != 1:
                continue
            arm = (signs*box.span*.5)@horizontal
            point = box.center+arm
            n = np.cross(g, point-optical)
            need(point[2] > 0. and np.linalg.norm(n) > 1.e-9, 'degenerate_ray')
            n = n/np.linalg.norm(n)
            if n@arm < 0.:
                n = -n
            normal = n[:2]/focus
            norm = np.linalg.norm(normal)
            need(norm > 1.e-12, 'singular_line')
            normal = normal/norm
            gain = 1./(point[2]*norm)
            x, y = n@u, n@v
            a, b = sx*x, sy*y
            need(min(a, b) > -1.e-8 and abs(a*a+b*b-1.) < 1.e-8, 'non_supporting_plane')
            jac = np.array([gain*(1.-a-b), gain*a*.5, gain*b*.5, 1.,
                            eye*normal[0], gain*x, gain*y, gain*(n@np.cross(g, arm))])
            rows.append(Row(eye, (sx, sy), point, normal, jac))
    return tuple(rows)


def design(rows, swap=False):
    mat = np.array([r.derivative for r in rows], float).reshape(-1, 8)
    need(np.isfinite(mat).all(), 'nonfinite_design')
    if swap:
        # Only shared span columns need remapping. Local pose coordinates
        # are eliminated separately within each visit.
        mat[:, [1, 2]] = mat[:, [2, 1]]
    return mat


# The same nuisance model is used in every visit. The two pose columns for
# translation and the yaw column always have visit-specific coefficients.
CASES = {
    'known': ((0,), False),
    'spans': ((0, 1, 2), False),
    'spans_out': ((0, 1, 2, 3), False),
    'spans_out_cx': ((0, 1, 2, 3, 4), False),
    'spans_pose': ((0, 1, 2), True),
    'spans_pose_out': ((0, 1, 2, 3), True),
    'spans_pose_out_cx': ((0, 1, 2, 3, 4), True),
}


def _orthogonal(matrix, values):
    """Residualize against normalized nuisance columns, including exact gauges."""
    if not matrix.size:
        return values.copy()
    length = np.linalg.norm(matrix, axis=0)
    good = length > TOL
    if not good.any():
        return values.copy()
    u, s, _ = np.linalg.svd(matrix[:, good]/length[good], full_matrices=False)
    q = u[:, s > TOL*s[0]]
    return values-q@(q.T@values)


def _local(mat, case, observed=None):
    cols, free_pose = CASES[case]
    x = np.asarray(mat, float)
    need(x.ndim == 2 and x.shape[1] == 8 and np.isfinite(x).all(), 'wrong_line_rows')
    selected = x[:, cols]
    if observed is not None:
        y = np.asarray(observed, float)
        need(y.shape == (len(x),) and np.isfinite(y).all(), 'wrong_observations')
        selected = np.column_stack([selected, y])
    return _orthogonal(x[:, 5:], selected) if free_pose else selected.copy()


def signal(matrix):
    """The residual Jacobian is all that can distinguish r locally."""
    a = matrix[:, 0]
    z = _orthogonal(matrix[:, 1:], a)
    strength = np.linalg.norm(z)
    if strength <= TOL*max(1., np.linalg.norm(a)):
        return np.zeros_like(a)
    return z


def bound(matrices, case):
    """Conditional 2-sigma detection floor, in mm. None means indistinguishable."""
    need(len(matrices) > 0, 'empty_group')
    j = np.vstack([_local(x, case) for x in matrices])
    z = signal(j)
    amplitude = float(np.linalg.norm(z))
    # A finite scalar radius direction does not imply all other directions
    # are determined. Keep the full-column test separate.
    length = np.linalg.norm(j, axis=0)
    full = (len(j) >= j.shape[1] and length.min() > TOL and
            np.linalg.svd(j/length, compute_uv=False)[-1] > TOL)
    return dict(px_per_mm=amplitude, min_radius_mm=2.*SIGMA_PX/amplitude if amplitude else None,
                full_rank=bool(full), rows=len(j))


def _fit(x, y):
    length = np.linalg.norm(x, axis=0)
    need(len(x) >= x.shape[1] and (length > TOL).all(), 'insufficient_rank')
    coef, _, rank, _ = np.linalg.lstsq(x/length, y, rcond=TOL)
    need(rank == x.shape[1], 'insufficient_rank')
    return coef/length


def challenge(matrices, readings, *, pose_free):
    """Synthetic-only check. Inputs are designs and signed observations.

    No radius, dimensions, camera labels or source IDs enter the estimator.
    Control A: sharp. Control B: sharp plus a common outward pixel bias.
    Trial: one radius in addition to B. All include a right-eye cx term.
    Each held-out pose is projected onto a fixed geometric complement.
    """
    case = 'spans_pose_out_cx' if pose_free else 'spans_out_cx'
    need(len(matrices) == len(readings) >= 3, 'incomplete_group')
    blocks = [_local(x, case, y) for x, y in zip(matrices, readings, strict=True)]
    need(all(len(b) == 4 for b in blocks), 'missing_silhouette')
    result = dict(accepted=False, reason='insufficient_rank')
    held = []
    for k in (-1, *range(len(blocks))):
        train = np.vstack([b for i, b in enumerate(blocks) if i != k])
        x, y = train[:, :-1], train[:, -1]
        z = signal(x)
        if not np.any(z):
            return result
        try:
            solution = _fit(x, y)
            bias = _fit(x[:, 1:], y)
            sharp = _fit(x[:, [1, 2, 4]], y)
        except ValueError:
            return result
        error = float(SIGMA_PX/np.linalg.norm(z))
        r = float(solution[0])
        if k < 0:
            result.update(r_mm=r, two_sigma_mm=2.*error)
        if r <= 2.*error:
            return dict(result, reason='no_positive_separation')
        if k >= 0:
            test = blocks[k]
            a, b = test[:, :-1], test[:, -1]
            errors = [float(np.linalg.norm(b-p)) for p in
                      (a@solution, a[:, 1:]@bias, a[:, [1, 2, 4]]@sharp)]
            if not errors[0] < min(errors[1:]):
                return dict(result, reason='held_pose_conflict')
            held.append(errors)
    return dict(result, accepted=True, reason='synthetic_only', held=len(held))
