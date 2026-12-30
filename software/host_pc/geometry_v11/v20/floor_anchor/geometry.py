"""Change a single physical scale around the midpoint of a calibrated pair."""
import numpy as np

from ...joint import lines
from ...panels import need
from .. import faceprint, hd, hd_probe
from ..constrained import ground


def recover(visits, frozen):
    need(len(visits) == 3 and frozen["diagnostic_only"] is True, "three_diagnostic_visits")
    cam = hd_probe.camera(frozen["cam"], require_hd=True)
    need(all(v.cam == cam for v in visits), "different_camera")
    keys = [s for v in visits for s in v.signatures]
    need(len(set(keys)) == len(keys) == 48, "duplicate_still")
    need(hd._plain([v.describe() for v in visits]) == frozen["independent"], "different_seed")
    linked = frozen["fits"]["linked"]
    need(linked.get("reason") == "ok" and len(linked["candidates"]) == 3, "missing_link")
    need(linked.get("stability") == "ok" and linked.get("transfer") == "ok", "unverified_link")
    layout = ground.Ground.make(visits)
    boxes = linked["candidates"]
    points = np.array([b["corners"] for b in boxes])
    centers = points.mean(1)
    sizes = np.array([b["dims"] for b in boxes])
    heights = .5*sizes[:, 2]-centers @ layout.layout.vertical
    yaw = np.radians(np.asarray(linked["yaw_adjustment_deg"]))
    p = np.r_[sizes[0], heights.mean(), np.c_[centers @ layout.tangent.T, yaw].ravel()]
    need(p.shape == (13,) and np.max(np.ptp(sizes, axis=0)) < 1.e-6
         and np.allclose(layout.vertices(p), points, atol=1.e-6, rtol=0.), "different_joint_model")
    for b in boxes:
        replay = hd_probe.geometry(b, cam)
        need(all(np.allclose(replay[k], b[k], rtol=0., atol=1.e-6)
                 for k in ("left", "right", "xyz")), "different_joint_projection")
    return layout, cam, p, boxes


def rescale(layout, p, cam, scale):
    """All horizontal angles, ratios and binocular mean projections stay fixed."""
    need(np.isfinite(scale) and scale > 0., "invalid_scale")
    m = np.array([cam["baseline_mm"]*.5, 0., 0.])
    t = p.copy()
    t[:3] *= scale
    t[3] = scale*p[3] + (scale-1.)*(layout.layout.vertical @ m)
    pos = t[4:].reshape(-1, 3)
    pos[:, :2] = scale*pos[:, :2] + (1.-scale)*(layout.tangent @ m)
    old, new = layout.vertices(p), layout.vertices(t)
    need(np.allclose(new, m+scale*(old-m), rtol=0., atol=1.e-6), "not_one_scale")
    difference = cam["fx"]*cam["baseline_mm"]*(1./new[..., 2]-1./old[..., 2])
    need(abs(difference).max() <= .75, "box_outside_native_tube")
    return t


def propose(layout, visits, cam, p, scale, audit):
    t = rescale(layout, p, cam, scale)
    result = ground.describe(layout, t, visits, cam)
    need(result["stability"] == "ok", result["stability"])
    for old, model in zip(layout.vertices(p), result["candidates"], strict=True):
        new = np.asarray(model["corners"])
        need(np.array_equal(lines.facing(new, cam), lines.facing(old, cam)), "changed_joint_face")
        a = lines.projection(old, cam)
        b = lines.projection(new, cam)
        need(np.allclose(a.mean(0), b.mean(0), atol=1.e-6, rtol=0.), "midpoint_drift")
    # Rebuild correspondences around the proposed geometry. No association
    # or depth fit is allowed to update any of its coordinates.
    train = layout.print_net(t, cam, [v.train for v in visits])
    faceprint.informative(train)
    audit["train_links"] = train.trace()
    check = layout.print_net(t, cam, [v.check for v in visits])
    confirmed = faceprint.confirm(check, layout.print_state(t))
    return dict(reason="ok", **result, associations=[audit["train_links"]],
                trace=[dict(midpoint_scale=scale)], print_check=confirmed, transfer="ok")
