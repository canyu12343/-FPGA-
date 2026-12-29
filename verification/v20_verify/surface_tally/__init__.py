"""Thread-local accounting of terminal Confirm.challenge decisions on CPython 3.12+.

No method replacement, retry, filesystem output or retained arrays. PY_UNWIND
must be subscribed globally. Ignore every other code object and thread before
inspecting a frame. A pre-existing debugger or profiler keeps its own tool ID.
"""
from collections import Counter, defaultdict
from contextlib import contextmanager
from math import ceil
import sys
from threading import get_ident
from weakref import WeakKeyDictionary

import numpy as np
from udp_contest_v9 import reliable
from geometry_v11.joint import current
from geometry_v11.v19 import acquire, fast_track, lock

_CHALLENGE = acquire.Confirm.challenge.__code__
_SURFACE = current.Patches.measure.__code__
_NATIVE = fast_track.Kernels.surface.__code__
_TRANSLATED = lock.translated.__code__
_REASONS = frozenset("""
lost_second_surface lost_binocular_edges different_surface changed_surface
motion_at_object broad_motion motion_near_object global_lighting_change
local_occlusion nearer_occlusion clipped_change poor_current_fit moving_box
outside_local_range motion_outside depth_outside signature_outside visibility_change
""".split())


def _min(row, key, value):
    row[key] = min(row.get(key, value), value)


def _geometry(row, key, value):
    v = round(float(value)*1000)
    row[key+"_millipx_sum"] += v
    row[key+"_millipx_max"] = max(row.get(key+"_millipx_max", v), v)


def _face(row, face, bands, strong, ok, error, raw, reference, weights):
    ids = face[ok[face]]
    n, s, k = len(face), int(strong[face].sum()), len(ids)
    row.update(audits=1, sites=n, strong=s, inliers=k)
    _min(row, "margin_min", k-ceil(max(8., .19*n, .52*s)))
    tests = dict(minimum8=k < 8, fraction19=k < .19*n, inlier52=k < .52*s)
    for name, group in zip(("x0", "x1", "x2", "x3", "y0", "y1", "y2", "y3"),
                           bands, strict=True):
        hits = int(ok[group].sum())
        margin = hits-ceil(max(1., .15*len(group)))
        row[name+"_sites"] += len(group)
        row[name+"_strong"] += int(strong[group].sum())
        row[name+"_inliers"] += hits
        _min(row, name+"_margin_min", margin)
        tests[name] = margin < 0
    # Do not attribute a residual veto to a surface which lacked coverage.
    if not any(tests.values()):
        e = error[ids]
        center = np.median(e)
        sigma = max(.10, np.median(abs(e-center))*1.4826)
        drift = np.median(abs(raw[ids]-reference[ids]))
        row["geometry_checks"] += 1
        _geometry(row, "abs_median", abs(center))
        _geometry(row, "sigma", sigma)
        _geometry(row, "drift", drift)
        tests.update(median=abs(center) >= .5, mad=sigma >= .50, drift=drift > .24)
        if not any(tests.values()):
            weights[ids] = min(.25, 30./k)/(sigma*sigma+center*center)
            row["pass"] += 1
            return k
    failures = [key for key, failed in tests.items() if failed]
    row["first."+failures[0]] += 1
    for key in failures:
        row["fail."+key] += 1
    return 0


class Tally:
    def __init__(self):
        self.totals = Counter(challenges=0, ok=0, rejected=0, lost_second_surface=0,
                              native_audits=0, portable_audits=0, native_disagreement=0,
                              portable_disagreement=0, unattributed=0, diagnostic_errors=0)
        self.anchors = defaultdict(Counter)
        self.faces = defaultdict(Counter)
        self._ids = WeakKeyDictionary()

    def report(self, *, detail=False):
        """Plain scalar counts, local anchor numbers only. No exception text."""
        rows = defaultdict(Counter)
        for group, values in self.faces.items():
            out = rows[group.split(".", 1)[1]]
            for k, v in values.items():
                if k.endswith("_min"):
                    _min(out, k, v)
                elif k.endswith("_max"):
                    out[k] = max(out.get(k, v), v)
                else:
                    out[k] += v
        result = dict(totals=dict(self.totals), anchors={k: dict(v) for k, v in self.anchors.items()},
                      faces={k: dict(v) for k, v in rows.items()})
        if detail:
            result["anchor_faces"] = {k: dict(v) for k, v in self.faces.items()}
        return result

    def _audit(self, anchor, tb):
        # Only the final traceback. __context__ may hold a failed first fit
        # that was replaced by a successful warp or an unrelated final veto.
        stage, surface, shift = "initial", None, None
        while tb is not None:
            code = tb.tb_frame.f_code
            if code is _TRANSLATED:
                stage = "translated"
            if code is lock.Lock.update.__code__:
                shift = tb.tb_frame.f_locals.get("shift")
            if code is _SURFACE or code is _NATIVE:
                surface = tb.tb_frame.f_locals
                native = code is _NATIVE
            tb = tb.tb_next
        if surface is None:
            self.totals["unattributed"] += 1
            return
        backend = "native" if native else "portable"
        route = ("translated" if stage == "translated" else
                 "zero_shift" if shift == (0, 0) else "initial")
        self.anchors[anchor]["lost."+route] += 1
        self.totals["lost."+route] += 1
        if native:
            p = surface["patches"]
            actual, weight = surface["count"], surface["weight"]
            conf = surface["conf"]
        else:
            p = surface["self"]
            actual, weight = surface["counts"], surface["weights"]
            conf = surface["c"]
        q = surface["q"]
        code, mask = q[p.y, p.x], conf[p.y, p.x]
        strong = reliable(code, mask) & ((mask & 192) == 192)
        raw = code.astype(float)/64.
        error = p.seed-raw
        ok = strong & (abs(error) < .78)
        expected = np.zeros_like(error)
        predicted = []
        for axis, ids, bands in zip(p.supported, p.by_face, p.regions, strict=True):
            row = self.faces[f"{anchor}.{stage}.axis{int(axis)}"]
            predicted.append(_face(row, ids, bands, strong, ok, error, raw, p.reference, expected))
        self.totals[backend+"_audits"] += 1
        if (np.count_nonzero(predicted) >= 2 or predicted != list(actual)
                or not np.array_equal(error, surface["residual"])
                or not np.array_equal(expected, weight)):
            self.totals[backend+"_disagreement"] += 1

    def _record(self, owner, outcome):
        if owner not in self._ids:
            self._ids[owner] = str(len(self.anchors)+1)
        key = self._ids[owner]
        row = self.anchors[key]
        if not row:
            provenance = getattr(owner, "provenance", {})
            row["paired"] = int(bool(provenance.get("paired_probes")))
            row["texture"] = int(bool(provenance.get("texture_probes")))
            engine = getattr(owner.lock, "engine", None)
            patch = getattr(engine, "patch", None)
            if patch is not None:
                for axis, face in zip(patch.supported, patch.by_face, strict=True):
                    row["axis"+str(int(axis))+"_sites"] = len(face)
        self.totals["challenges"] += 1
        row["challenges"] += 1
        if isinstance(outcome, BaseException):
            reason = outcome.args[0] if outcome.args else None
            reason = reason if type(reason) is str and reason in _REASONS else "other"
            for counts in (row, self.totals):
                counts["rejected"] += 1
                counts[reason] += 1
            if reason == "lost_second_surface":
                self._audit(key, outcome.__traceback__)
            return
        ev = outcome["evidence"]
        registered = int(any(ev["registration_px"]))
        for counts in (row, self.totals):
            counts["ok"] += 1
            counts["registered_ok"] += registered
        for name in ("native_px", "contour_px", "shift_px"):
            if name in ev:
                _geometry(row, name[:-3], ev[name])


@contextmanager
def observe(confirm=None):
    """Watch this thread's Confirm calls, or just one specified instance."""
    m = sys.monitoring
    events = m.events
    tool = next((i for i in (3, 4) if m.get_tool(i) is None), None)
    if tool is None:
        raise RuntimeError("no_free_monitoring_slot")
    tally = Tally()
    thread = get_ident()

    def terminal(code, offset, outcome):
        if code is not _CHALLENGE or get_ident() != thread:
            return
        try:
            owner = sys._getframe(1).f_locals["self"]
            if confirm is None or owner is confirm:
                tally._record(owner, outcome)
        except Exception:
            tally.totals["diagnostic_errors"] += 1

    m.use_tool_id(tool, "surface_tally")
    try:
        m.register_callback(tool, events.PY_RETURN, terminal)
        m.register_callback(tool, events.PY_UNWIND, terminal)
        m.set_local_events(tool, _CHALLENGE, events.PY_RETURN)
        m.set_events(tool, events.PY_UNWIND)
        yield tally
    finally:
        m.set_events(tool, 0)
        m.set_local_events(tool, _CHALLENGE, 0)
        m.register_callback(tool, events.PY_RETURN, None)
        m.register_callback(tool, events.PY_UNWIND, None)
        m.free_tool_id(tool)
        tally._ids.clear()
