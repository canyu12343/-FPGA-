"""Can a real floor and two native walls separate disconnected proposals?

Only run this diagnostic when the ordinary compact route stopped at
multiple elevated components. No new solution can displace an existing
solid. A printed interface, moving surface, competing pair, and unobserved
floor remain hard vetoes. Count every failed branch for the later audit.
"""
from collections import Counter

import cv2
import numpy as np

from geometry_v11 import field_solve, measure
from geometry_v11.joint import current, facets, lines, uprights
from geometry_v11.optics import bootstrap, native, projective as pg, support
from geometry_v11.panels import need
from geometry_v11.quality import solid_evidence, visibility
from geometry_v11.v19 import acquire, discover_compact as dense, metric_lines, metric_native


def elevations(chart, ev):
    """Same pixel admission and connectivity as discover_compact.component."""
    q, stable = ev.observed
    v, u = np.nonzero(stable & (q > 0) & (q < 6144))
    need(len(u) >= 100, "no_strong_pixels")
    x, y, d = chart.chart(np.column_stack([u, v]), q[v, u]/64.)
    gap = d*chart.h/chart.B
    rise = gap-y
    eligible = (rise > 7.) & (rise < 1.5*gap) & (d > 4.3)
    need(eligible.sum() >= 100, "no_elevated_stack")
    mask = np.zeros(q.shape, "u1")
    mask[v[eligible], u[eligible]] = 1
    connected = cv2.dilate(mask, np.ones((3, 3), "u1"))
    groups, tags, stats, _ = cv2.connectedComponentsWithStats(connected)
    primary = tags[v, u]
    items = []
    for k in range(1, groups):
        _, _, w, h, area = stats[k]
        if w >= 26 and h >= 13 and area >= 100:
            keep = eligible & (primary == k)
            items.append((int(w), x[keep], d[keep], rise[keep]))
    return items


def direct_contact(chart, ev, proposal):
    """Both ends of each bottom edge must transfer to a real measured wall.

    Project measured Q6 interior samples into the normal of each contact
    line. The two optical eyes must measure the same line direction, then
    the foot of that wall must lie within the original floor residual. No
    inferred continuation or merged rear edge can supply this evidence.
    """
    pose = pg.Pose.read(proposal["corners"], chart.cam)
    strokes = {s.ends: s for s in metric_lines.locate(ev.eyes, pose)}
    mask = metric_native.samples(ev, pose)
    offsets = []
    fb = chart.cam["fx"]*chart.B
    eyes = np.array([[0., 0., 0.], [chart.B, 0., 0.]])
    p = pose.points()
    for i, far in enumerate((2, 4)):
        key = (0, far)
        need(key in strokes, "unresolved_contact_line")
        bottom = strokes[key]
        normals = metric_native.plane_from_line(bottom, chart.cam, chart.n)
        need(abs(normals[0]@normals[1]) > .99, "unpaired_wall_basis")
        normal = normals[0]+np.sign(normals[0]@normals[1])*normals[1]
        normal /= np.linalg.norm(normal)
        need(abs(normal@pose.axes[2-i]) > .985, "incompatible_contact_axis")
        records = [(t, r) for t, axis, r in mask.records if axis == 2-i]
        need({t for t, _ in records} == {1, 2}, "incomplete_contact_windows")
        for _, data in records:
            need(len(data) >= 4, "sparse_contact_interior")
            distance = fb*np.median((data[:, :3]@normal)/data[:, 4])
            for f in (.25, .75):
                origin = lines.projection(
                    ((1.-f)*p[:1]+f*p[far:far+1]), chart.cam)[:, 0]
                rays = metric_native._bearing(bottom, chart.cam, origin)
                denominator = rays@normal
                need(np.min(abs(denominator)) > .15, "grazing_contact")
                depth = (distance-eyes@normal)/denominator
                need(np.min(depth) > 0., "invalid_contact_range")
                contact = (eyes+rays*depth[:, None])@chart.n+chart.h
                need(np.max(abs(contact)) < .04*chart.h, "contact_above_ground")
                offsets.extend(contact.tolist())
    return dict(contact_max_mm=float(np.max(np.abs(offsets))), contact_n=len(offsets))


def _rows(chart, ev, frames, audit):
    regions = elevations(chart, ev)
    audit["components"] = len(regions)
    need(len(regions) > 1, "no_second_component")
    q, mask = ev.observed
    histories = []
    audit["regions"] = histories
    original = uprights.accumulate(chart, q, mask)
    clusters = []
    for width, x, d, rise in regions:
        record = dict(width=width, pixels=len(x))
        histories.append(record)
        try:
            need(len(x) >= 100, "sparse_compact")
            cols, mode = dense.profile_columns(chart, x, d, rise)
            record["columns"] = len(cols.x)
            rows = dense.propose(chart, ev.eyes, cols, mode)
            record["candidates"] = len(rows)
        except measure.NUMERIC as exc:
            record["reason"] = str(exc)[:64]
            continue
        fits = []
        rejected = Counter()
        for row in rows:
            try:
                proposal, checks = bootstrap.evaluate(chart, q, mask, ev.eyes, original, row)
                votes = field_solve.witness(proposal["corners"], frames, chart.cam)
                fits.append((proposal, dict(checks, observations=votes)))
            except measure.NUMERIC as exc:
                rejected[str(exc)[:64]] += 1
        record.update(witnessed=len(fits), veto=dict(rejected))
        if fits:
            clusters.append((width, fits))
    need(clusters, "no_contact_candidate")
    need(len(clusters) == 1, "competing_components")
    width, fits = clusters[0]
    need(width <= chart.F/3., "not_compact")
    # The original sparse flat-panel test is mandatory, *plus* the four
    # cross-wall transfers. Do not switch to a runner-up after a failure.
    result, _ = facets.choose(sorted(fits, key=lambda item: -item[1]["score"]))
    audit["held"] = dense.cross_fold(ev, chart.cam, np.asarray(result["corners"]))
    proposal = dict(result, method="facets", unassisted_check=False, adjusted=False,
                    dual_support=False)
    audit["contact"] = direct_contact(chart, ev, proposal)
    return proposal


def prior_receipt(chart, ev, frames, audit):
    """Record the vetoed faces. No branch here may return a replacement."""
    q, mask = ev.observed
    cols = uprights.accumulate(chart, q, mask)
    attempts = []
    for row in facets.hypotheses(chart, ev.eyes, cols):
        receipt = {}
        attempts.append(receipt)
        try:
            model, checks = bootstrap.evaluate(chart, q, mask, ev.eyes, cols, row)
            field_solve.witness(model["corners"], frames, chart.cam)
            receipt.update(sparse_px=float(checks["flat_test"]["gain_px"]))
        except measure.NUMERIC as exc:
            receipt.update(original=str(exc)[:64])
            continue
        try:
            receipt["cross"] = dense.cross_fold(ev, chart.cam, np.asarray(model["corners"]))
        except measure.NUMERIC as exc:
            receipt.update(transfer_veto=str(exc)[:64])
        try:
            receipt["contact"] = direct_contact(chart, ev, model)
        except measure.NUMERIC as exc:
            receipt.update(contact_veto=str(exc)[:64])
    audit["diagnostics_only"] = attempts


def attempt(frames, cam, trace, audit):
    need(trace.get("floor_observed") is True and trace.get("motion", 2.) <= 1.,
         "unobserved_floor")
    need(trace.get("compact_error") == "ambiguous_dense_component", "not_ambiguous_topology")
    ev = native.Evidence(frames)
    chart, _ = support.fit(ev, cam, trace["motion"])
    if trace.get("sides") != "no_complete_pair" or trace.get("lid") in ("competing_lid_fits", "ok"):
        try:
            prior_receipt(chart, ev, frames, audit)
        except measure.NUMERIC as exc:
            audit["diagnosis"] = str(exc)[:64]
        raise ValueError("prior_ambiguity")
    candidate = _rows(chart, ev, frames, audit)
    work = dict(trace, source="measured_compact")
    engine = current.Refit(chart, ev.eyes, *ev.observed, candidate)
    acquire.half_check(work, ev, engine)
    visibility.check(frames, chart.cam, candidate)
    solid_evidence.check(candidate, chart.cam, ev.eyes, ev.observed, refit=engine)
    initial = acquire.Initial(chart, ev, candidate, engine, work)
    installed = acquire.reviewed(initial, frames, "refine")
    audit["contact_final"] = direct_contact(chart, ev, installed.proposal)
    audit["applied"] = True
    return dict(installed.proposal, tested_only=True, released=False)
