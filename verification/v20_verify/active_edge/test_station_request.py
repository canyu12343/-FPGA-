"""Socket-free /repeat contract. Only synthetic poses and scalar exposure stamps."""
from begin import room, start
from http.client import HTTPMessage
import json
from time import perf_counter
from types import SimpleNamespace as NS
import unittest

if __name__ == "__main__":
    start()

from route import cases, pair, step, sample, p, printed, np
from geometry_v11 import measure
from geometry_v11.quality import replicate
from geometry_v11.studio.inspection import Inspection, Timed
from geometry_v11.studio.repeated import Visit
from geometry_v11.studio.server import Web
from geometry_v11.v20.turn_compare import Evidence, Review, notice
from geometry_v11.v20.turn_compare.station import CompareTrigger, Context


def changed_route(strict):
    # Look for a real decision change. No fixed object dimensions or C angle.
    for offset in (0, -1, 1):
        for index, (cam, a) in enumerate(cases()):
            if index % 8 == 0:
                room()
            try:
                base = pair(cam, a, strict, offset)
            except ValueError:
                continue
            if not base:
                continue
            state, receipt, _, first, _ = base
            for code in "LWH":
                chosen, msg = p.refocus(state, receipt, cam, first, code, printed=strict)
                if chosen.target.turn == state.target.turn:
                    continue
                b = state.visits[1].corners
                # The outer edge of the new hand interval cannot satisfy the old turn.
                direction = 1 if chosen.target.turn > state.target.turn else -1
                c = step(b, cam, chosen.target.turn + direction*chosen.target.tolerance)
                return cam, (a, b, c), code, first, state.target, chosen.target, msg
    raise AssertionError(f"no changed C target in synthetic routes (printed={strict})")


def install(desk, cam, xyz, n):
    def stamp(i):
        return dict(id=i, tick=str(i*642512), generation=2, epoch=99,
                    capture_class=42, cal=7, crc=i+23)
    frames = [stamp(n*160+i) for i in range(8)]
    f = frames[-1]
    box = dict(measure.geometry(sample(xyz, cam).spans, xyz, cam), method="facets", fresh=False)
    request = f"observation-{n}"
    report = dict(request=request, origin="inspection", live=False, mode="measure",
                  outcome="solid", rx_generation=1, capture_class=42, frames=frames,
                  frame=f, box=box, cam=cam, motion=.2, accuracy_verified=False,
                  acquisition=dict(post_trigger=True),
                  evidence=dict(route="review", solver="v19_refine", used_reference=False,
                                visibility="checked", combined="ok", floor_observed=True,
                                source="measured_floor", motion=.2, support_policy="whole_frame",
                                top="ok", perimeter=dict(clear=True)))
    latest = dict(frame_id=f["id"], certificate=dict(tick=int(f["tick"])),
                  cfg_epoch=f["epoch"], calib_id=f["cal"], generation=f["generation"],
                  crc32=f["crc"])
    desk.stream.rx.read = lambda now: (1, [dict(latest, seconds=now)], None, None)
    desk.report = Timed((report, None), perf_counter()+90.)
    desk.state = dict(phase="ready", request=request)
    if isinstance(desk, CompareTrigger):
        # Model only the outcome of print matching. Keep the real geometry,
        # same-wall arrival tests, pending owner and token chain.
        if n == 1:
            desk._context = Context("aimed", (), perf_counter()+180.)
        ctx = desk._context
        visit = Visit.from_report(report, 1)
        shapes = [o.visit.shape for o in ctx.prior]
        if ctx.prior:
            printed.check_arrival(ctx.prior[-1].visit.corners, visit.corners, cam,
                                  shapes, visit.shape, desk.series.target)
        shapes.append(visit.shape)
        if n < 3:
            target = printed.plan(visit.corners, cam, shapes)
            if target is None:
                raise AssertionError("unavailable printed route")
            evidence = (*ctx.prior, Evidence(visit, box, None, None))
            check = Review(evidence, notice("collecting", n), target)
        else:
            summary = replicate.compare(shapes)
            check = Review((), notice("compared", n, 3, mm=summary["median_mm"],
                                     volume_cm3=summary["median_volume_cm3"]))
        desk._pending = request, ctx, check
    return report


def post(desk, request, token, *axes, enabled=True, live=True):
    web = object.__new__(Web)
    web.path = "/repeat"
    web.server = NS(origin="http://station.test", desk=desk, axis_guidance=enabled,
                    stream=desk.stream if live else None)
    h = web.headers = HTTPMessage()
    h["Host"], h["Origin"] = "station.test", web.server.origin
    h["Content-Length"], h["X-OmniStereo"] = "0", "studio-v11"
    h["X-Observation"], h["X-Series"], h["X-Upright"] = request, token, "confirmed"
    for value in axes:
        h["X-View-Axis"] = value
    web.reply = lambda status, mime, body=b"", extra=b"": (status, json.loads(body) if body else None)
    return web.do_POST()


class StationRequest(unittest.TestCase):
    def test_ordinary_and_printed(self):
        for strict in (False, True):
            with self.subTest(printed=strict):
                self.exercise(strict)

    def exercise(self, strict):
        cam, points, code, first, old, new, forecast = changed_route(strict)
        with self.assertRaisesRegex(ValueError, "aim_turn"):
            old.check(points[1], points[2], sample(points[2], cam), cam)
        desk = (CompareTrigger if strict else Inspection)(NS(rx=NS(closed=False), fault=False))
        self.addCleanup(desk.close)
        token, ids, dims = "aimed", [], []
        for n, point in enumerate(points, 1):
            room()
            row = install(desk, cam, point, n)
            request = row["request"]
            ids.append(row["frame"]["id"])
            dims.append(row["box"]["dims"])
            saved = desk.series
            if strict:
                pending = desk._pending
            if n != 2:
                for axis in ("L", "W", "H", "LW", "LH", "WH", "LWH"):
                    self.assertEqual(post(desk, request, token, axis), (200, dict(
                        phase="rejected", reason="view_axis_requires_second")))
            else:
                for bad in [("",), ("w",), ("WL",), ("WW",), ("H ",), ("L,W",),
                            ("L", "W"), ("H", "H"), ("W10",)]:
                    self.assertEqual(post(desk, request, token, *bad)[0], 400, bad)
                self.assertEqual(post(desk, request, token, code, enabled=False)[0], 400)
                self.assertEqual(post(desk, request, token, code, live=False)[0], 400)
                self.assertEqual(post(desk, request, "stale", code)[1]["phase"], "rejected")
                self.assertEqual(post(desk, "other", token, code)[1]["phase"], "rejected")
            self.assertIs(desk.series, saved)
            if strict:
                self.assertIs(desk._pending, pending)
                self.assertIs(desk._context, pending[1])

            status, msg = post(desk, request, token, *((code,) if n == 2 else ()))
            self.assertEqual((status, msg["phase"], msg.get("total")), (200, "recorded", n), msg)
            self.assertEqual(msg["frames"], ids)
            np.testing.assert_allclose(msg["mm"], dims, rtol=1e-10)
            self.assertTrue(msg["feedback"])
            self.assertFalse(msg["accuracy_verified"])
            if n == 2:
                self.assertEqual(msg["view_priority"], dict(axes=code, stop=3, forecast=True,
                                                           metric_authorized=False))
                self.assertEqual(msg["next_view"], forecast["next_view"])
            else:
                self.assertNotIn("view_priority", msg)
            if strict:
                self.assertEqual(msg["turn_comparison"]["frames"], ids)
                self.assertEqual(msg["turn_comparison"]["kind"], "collecting" if n < 3 else "compared")
            if n < 3:
                target = first if n == 1 else new
                self.assertEqual(desk.series.target, target)
                self.assertEqual(msg["next_view"], target.receipt())
                token = msg["next"]
                self.assertTrue(token)
                self.assertEqual(desk.series.token, token)
                if strict:
                    self.assertEqual(desk._context.token, token)
            else:
                self.assertIsNone(desk.series)
                self.assertFalse(msg["next"])
                self.assertNotIn("next_view", msg)
                self.assertTrue(msg["summary"]["show_model"])
                if strict:
                    self.assertIsNone(desk._context)


if __name__ == "__main__":
    unittest.main()
