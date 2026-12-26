"""Missing floor, frontal view: verify an actual roof before looking for a rear edge."""
import numpy as np

from .. import panels
from ..joint import lines
from ..optics import bootstrap, native
from ..panels import need


def plane(wall, uv, rays, depth, cam):
    """Fit a measured plane in the two-dimensional complement of a vertical face."""
    n = wall.normal
    fb = cam["fx"]*cam["baseline_mm"]
    downward = panels.unit([0., 1., 0.]-n*n[1])
    lateral = panels.unit(np.cross(n, downward))
    axes = np.stack([downward, lateral])
    surface = rays*(fb/depth[:, None])
    level = surface@downward
    low, high = np.percentile(wall.xyz@downward, [2., 98.])
    x0, x1 = np.percentile(wall.xyz@lateral, [2., 98.])
    # The roof must lie behind the measured wall and begin at its upper
    # border. A room wall or the ground below it is not a positive vote.
    behind = rays@n*(fb/wall.distance)-depth
    ids = np.flatnonzero((behind > .30) & (abs(level-low) < .3*(high-low)) &
                         (surface@lateral > x0) & (surface@lateral < x1))
    need(len(ids) >= 18, "no_roof_band")
    design = rays[ids]@axes.T
    obs = depth[ids]
    rng = np.random.default_rng(710221)
    choices = rng.integers(len(ids), size=(min(1536, 9*len(ids)), 2))
    choices = choices[abs(np.linalg.det(design[choices])) > .003]
    need(len(choices), "narrow_roof")
    poses = np.linalg.solve(design[choices], obs[choices, None])[:, :, 0]
    poses = poses[(poses[:, 0] > 0.) & (abs(poses[:, 1]) < .35*poses[:, 0])]
    need(len(poses), "tilted_roof")
    errors = (poses@design.T-obs)/.23
    merit = np.maximum(0., 1.-errors*errors).sum(1)
    p = poses[merit.argmax()]
    for _ in range(5):
        weight = np.maximum(0., 1.-((design@p-obs)/.30)**2)**2
        p, _, rank, _ = np.linalg.lstsq(design*weight[:, None], obs*weight, rcond=None)
        need(rank == 2, "degenerate_roof")
    normal = panels.unit(p@axes)
    need(normal[1] > .64 and abs(normal[0]) < .35 and normal[2] > -.08,
         "tilted_roof")
    chosen = ids[abs(design@p-obs) < .22]
    need(len(chosen) >= max(18, len(ids)*.52), "unconfirmed_roof")
    centered = uv[chosen]-uv[chosen].mean(0)
    span = np.linalg.svd(centered, compute_uv=False)/np.sqrt(len(chosen))
    need(span[0] > 16. and span[1] > 3., "unresolved_roof_span")
    return normal, fb/np.linalg.norm(p), chosen, surface[chosen]


def find(wall, uv, rays, depth, ev, cam):
    """One measured wall alone is never enough. Require native roof and two folds."""
    normal, distance, ids, points = plane(wall, uv, rays, depth, cam)
    x, y = uv[ids].T
    pred = cam["fx"]*cam["baseline_mm"]*(rays[ids]@normal)/distance
    for part in (1, 2):
        kept = ev.pairs[part, y, x]
        delta = ev.med[part, y, x]/64.-cam["d_cx"]-pred
        need(kept.sum() >= .6*len(ids) and np.median(abs(delta[kept])) < .22,
             "unstable_roof")
    head, foot = np.percentile(wall.xyz@normal, [2., 98.])
    scale = float(np.median(wall.xyz[:, 2])/cam["fx"])
    need(abs(distance-head) < .15*(foot-head), "detached_roof")
    chart = native.Chart((-normal, foot+4.*scale), cam)
    model, _ = bootstrap.lid(chart, ev)
    c = np.asarray(model["corners"])
    basis, extent = lines.basis(c)
    need(abs(basis[2]@wall.normal) > .985 and abs(c[1]@normal-distance) < 3.*scale,
         "inconsistent_roof")
    # Check the association on both observed surfaces in world coordinates.
    # The completed solid must cover the actual samples, not just their lines.
    for measured, index, origin in ((wall.xyz, 2, c[0]), (points, 0, c[1])):
        local = (measured-c[0])@basis.T
        inside = np.all((local >= -3.*scale) & (local <= extent+3.*scale), axis=1)
        reference = float(origin@basis[index])
        need(abs(reference) > 1., "edge_on_view")
        err = ((measured-origin)@basis[index] * cam["fx"]*cam["baseline_mm"] /
               (measured[:, 2]*reference))
        need(np.mean(inside & (abs(err) < .35)) >= .78, "unrelated_roof")
    return chart, dict(model, method="top"), dict(
        source="roof_and_wall", support_counts=[len(wall.xyz), len(ids)],
        normal=chart.n.tolist(), height_mm=chart.h, floor_observed=False)
