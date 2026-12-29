"""Small arithmetic receipts only. No image, replay or hardware access."""
from hashlib import sha256
import json
import sys
from unittest import TestCase, main

if __package__:
    from . import audit_playback as audit
else:
    import audit_playback as audit

P = 1000.*3024*750/94_400_000


def fixture(n=4, *, issued=None, retired=None, pipeline=True):
    """Build plain numbers to test accounting independently of the movie code."""
    lag, queue, service = [0.]*n, [0.]*n, [1.]*n
    if n == 4 and pipeline:
        lag = [.5, .5, P+1., 4.]
        queue = [.1, P+.5, 1., .1]
        service = [P+1., 1., .8, 1.]
    a = [i*P+t-lag[0] for i,t in enumerate(lag)]
    d = [x+y+z for x,y,z in zip(a, queue, service)]
    events, deliveries, audits = [], [], []
    decisions, timeline, permits = [], [], []
    if issued:
        seal, first = issued+94, issued+4
        events.append(dict(generation=1, issued=issued, first=first, last=issued+14, seal=seal,
                           incomplete=seal > n, retired=retired, why="no_target" if retired else None,
                           stationary=n >= issued+14 and (retired is None or retired > issued+14)))
        if n >= seal:
            deliveries.append(dict(generation=1, issued=issued, first=first,
                                   last_live=issued+14, released=seal))
            audits.append(dict(visit=1, first=first, eligible=True, reason="ok", start=3., ready=3.1))
    for k in range(1,n+1):
        active = bool(issued and issued <= k < (retired or n+1))
        status = "request" if k == issued else "held" if active else "no_target"
        timeline.append([k,status,int(active)])
        ok = active and k > issued+94
        decisions.append([k,ok,False,"ok" if ok else "no_current_measurement"])
        if ok:
            permits.append(k)
    missed = [1,2,3] if pipeline and n == 4 else []
    playback = dict(physical=False, scope="one_process_memory_diagnostic",
                    arrival_ms=a, decided_ms=d, interarrival_hz=(n-1)*1000/a[-1],
                    total_s=(d[-1]+50.)/1000., missed_deadlines=len(missed),
                    permitted_by_deadline=permits.copy(), joint_by_deadline=[])
    if pipeline:
        playback["pipeline"] = dict(
            period_s=P/1000., arrival_lag_ms=lag, queue_ms=queue, preparation_ms=[1.]*n,
            source_hz=n*1000/(n*P+lag[-1]),
            through_decision_hz=n*1000/(n*P+lag[-1]+d[-1]-a[-1]),
            missed_decisions=missed, missed_arrivals=[3] if missed else [],
            max_ahead=1, max_pending_history=1, peak_process={}, late_preparations=[])
    return dict(binding=dict(frame_count=n), synthetic=True, physical=False, blind=False,
                diagnostic_only=True, metric_authorized=False, accuracy_verified=False,
                transport="memory", identity_verified=False, rtl_continuous=False,
                decoder=audit.PIPELINE if pipeline else "audited_native_projection_v1",
                hands_free=dict(authorized=False, solved_after_end=False,
                                session=dict(first=1,last=n,cut=None,events=events)),
                delivered=deliveries, audit=audits, nominal_hz=1000./P,
                playback=playback, timeline=timeline, decisions=decisions,
                permitted=permits, joint_permitted=[])


class Accounting(TestCase):
    def test_arrival_queue_service_separate_and_distinct_denominators(self):
        doc = fixture()
        got = audit.analyze(doc, frames=True)
        self.assertEqual(got["late_by_stage"], dict(consumer=1, queue=1, arrival=1))
        self.assertAlmostEqual(got["frames"][0]["slack_ms"], -1.6)
        self.assertEqual(got["counts"]["timely_decisions"], 1)
        self.assertEqual(got["through_decision_hz"]["timely_permits"], 0)
        self.assertAlmostEqual(got["through_decision_hz"]["timely_decisions"],
                               1000/(4*P+4.+1.1))
        self.assertAlmostEqual(got["wall_hz"]["timely_decisions"],
                               1./doc["playback"]["total_s"])
        self.assertEqual(audit.analyze(fixture(pipeline=False))["ms_p50_p95_max"]["queue_ms"], None)

    def test_retired_before_release_and_no_early_rescue(self):
        doc = fixture(66, issued=35, retired=50)
        got = audit.analyze(doc)
        event = got["windows"][0]
        self.assertTrue(event["stationary"])
        self.assertFalse(event["delivered"])
        self.assertEqual(event["held_after_seal_frames"], 0)
        self.assertEqual([r["earliest_possible"] for r in got["unissued_lower_bounds"]], [231,332])
        self.assertEqual([r["min_prefix_shards"] for r in got["unissued_lower_bounds"]], [11,16])
        doc["decisions"][49][1] = True
        with self.assertRaisesRegex(ValueError, "premature_permit"):
            audit.analyze(doc)
        self.assertEqual(audit.analyze(fixture(132, issued=35, retired=50))["counts"]["permits"], 0)

    def test_permit_at_next_callback_and_exact_inclusive_deadline(self):
        doc = fixture(133, issued=35, retired=132)
        t = doc["playback"]
        t["decided_ms"][0] = P
        t["decided_ms"][130] = t["arrival_ms"][130]+P+.01
        t["pipeline"]["queue_ms"][131] = .5
        t["missed_deadlines"] = 1
        t["pipeline"]["missed_decisions"] = [131]
        t["permitted_by_deadline"] = [130]
        got = audit.analyze(doc)
        self.assertEqual(got["counts"]["permits"], 2)
        self.assertEqual(got["timely_permits"], [130])
        self.assertEqual(got["windows"][0]["first_timely_permit"], 130)
        self.assertEqual(got["missed_decisions"], [131])
        doc["decisions"][128][1] = True
        with self.assertRaisesRegex(ValueError, "premature_permit"):
            audit.analyze(doc)

    def test_digest_scope_clock_and_tampering(self):
        doc = fixture()
        body = json.dumps(doc).encode()
        seal = sha256(body).hexdigest()
        self.assertEqual(audit.parse(body, seal), doc)
        with self.assertRaisesRegex(ValueError, "receipt_sha256"):
            audit.parse(body+b" ", seal)
        with self.assertRaisesRegex(ValueError, "label_and_live"):
            audit.read("../elsewhere", seal)
        for key in ("blind", "physical", "metric_authorized"):
            with self.assertRaisesRegex(ValueError, "synthetic_nonblind"):
                audit.analyze(dict(doc, **{key:True}))
        doc["playback"]["pipeline"]["missed_decisions"] = [1]
        with self.assertRaisesRegex(ValueError, "pipeline_deadline"):
            audit.analyze(doc)
        doc["playback"]["arrival_ms"][1] = float("nan")
        with self.assertRaisesRegex(ValueError, "invalid_time"):
            audit.analyze(doc)


if __name__ == "__main__":
    if sys.platform == "win32":
        import psutil
        process = psutil.Process()
        process.cpu_affinity(process.cpu_affinity()[-1:])
        process.nice(psutil.BELOW_NORMAL_PRIORITY_CLASS)
    main()
