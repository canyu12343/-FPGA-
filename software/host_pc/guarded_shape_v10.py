"""Cross-check two whole rigid fits for offline inspection.

The raw Q6 location and mesh never depend on this comparison. Never splice
lengths from one pose into another. Carry all vetoes with an alternate and
never turn a V9 refusal into an approved measurement.
"""
from cuboid_review_v10 import np, need, FAIL, box_pose, bounds, box_iou, sensitivity
from lazy_geometry_v10 import review as estimate

METHOD = "evidence_review_10.5"

def original_model(position, prior, cam, size):
    need(prior.get("valid") and position["found"], "missing_original")
    f = prior["fit"]
    need(f.get("converged") and f.get("paired", 0) >= 3, "no_rigid_solution")
    need(f.get("p80_px", 1.) <= .25 and f.get("silhouette_iou", 0.) >= .90, "inconsistent_outline")
    d = f.get("observed_depth", {})
    need(min(d.get("support", 0.), d.get("coverage", 0.)) >= .60 and
         max(d.get("depth_p50_px", 1.), f.get("depth_p50_px", 1.)) <= .125, "sparse_original")
    veto = f.get("veto", [])
    need(not set(veto).difference({"uncertainty", "unresolved_height", "thin_side_without_roof",
                                  "underresolved_width", "unresolved_width"}), "unsupported_original")
    model = box_pose(prior, cam)
    pts = np.asarray(model["corners_xyz_mm"])
    z = pts[:, 2]
    need(np.isfinite(pts).all() and z.min() > 0. and 135. < model["xyz_mm"][2] < 4500., "invalid_scene")
    fb = cam["fx"] * cam["baseline_mm"]
    left = np.asarray(model["corners_px"])
    right = left.copy()
    right[:, 0] -= fb / z + cam["d_cx"]
    for path in (left, right):
        need((path >= 2.).all() and (path <= np.asarray(size[::-1]) - 3.).all(), "clipped_original")
    loc = position["position"]
    iou = box_iou(bounds(left), loc["box"])
    target = fb / loc["xyz_mm"][2]
    need(iou >= .5 and fb / z.max() - .25 <= target <= fb / z.min() + .25, "unrelated_original")
    spans = [float(prior[k]) for k in ("L_mm", "W_mm", "H_mm")]
    need(min(spans) > 2.5 and spans[0] >= spans[1], "unsupported_spans")
    return dict(model, source="original", model="rigid", basis="independent",
                overlap=iou, spans_mm=spans, volume_cm3=float(np.prod(spans) * .001))

def trust(prior, candidate, limits):
    f = prior["fit"]
    a = f.get("alignment", {})
    z = prior["H_mm"]
    s = a.get("sigma_mm", 0.)
    # Agreement is necessary, not sufficient: the alternate fit must also
    # have incomplete face evidence or lack a converged perturbation control.
    clear = all(a.get(k, {}).get("corr", 0.) >= .95 and a[k].get("samples", 0) >= 64
                for k in ("top", "floor"))
    aligned = clear and 0. < s <= .10 * z and abs(a["height"] - z) <= 3. * s
    flags = f.get("statistics", {})
    tight = max(f.get("depth_p50_px", 1.), f["observed_depth"]["depth_p50_px"]) <= 4. / 64.
    independent = aligned and tight and (flags.get("soft") or flags.get("locked"))
    thin = "thin_side_without_roof" in f.get("veto", ())
    uncertain = not limits or bool(limits["questions"])
    if not uncertain: return "keep_supported"
    if not candidate or candidate["basis"] == "native": return "observed_original"
    if independent: return "shared_top_floor"
    if thin and tight and f["silhouette_iou"] >= .95: return "narrow_projection"
    return "keep_refined"

def screen(position, shape, prior, cam, size):
    need(shape["field_verified"] is False, "bad_offline_scope")
    if shape["state"] == "v9_retained":
        return shape
    base = dict(shape, method=METHOD)
    if not position["found"]:
        need("candidate" not in shape, "shape_without_location")
        return base
    refined = shape.get("candidate")
    try:
        model = original_model(position, prior, cam, size)
        route = trust(prior, refined, shape.get("limits"))
    except FAIL as exc:
        model, route = None, str(exc) or type(exc).__name__
    if route in ("shared_top_floor", "observed_original", "narrow_projection"):
        return dict(method=METHOD, state="diagnostic", field_verified=False, candidate=model,
                    reason="unverified_original", audit=dict(decision=route, veto=prior["fit"]["veto"],
                        camera=sensitivity(model, cam), previous=shape))
    if refined and refined["basis"] == "native":
        return dict(method=METHOD, state="unresolved", field_verified=False, reason="unverified_seed",
                    audit=dict(decision=route, previous=shape))
    return dict(base, audit=dict(decision=route))

def review(left, right, q, c, cam):
    p, shape, rec = estimate(left, right, q, c, cam)
    return p, screen(p, shape, rec["current"], cam, q.shape), rec
