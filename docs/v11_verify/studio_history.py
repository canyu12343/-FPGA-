"""Local read-only review of the specific sealed *development* comparison.

The browser selects only an ordinal from this immutable, verified roster.
No external URL, path, capture split or filename is accepted over HTTP.
"""
import threading
import time
import zlib
from dev_pixels import cv2, get, np, sha, require
from field_receipts import local, session
from field_registration import bursts
from hallway_replay import groups
from field_lab_score import verify
from field_predict import data_hash
from geometry_v11 import measure
from udp_contest_v9 import reliable


SESSION = "hallway_20261222_203309"
EARLY = "hallway_20261222_192705"
PREDICTIONS = "corridor_lab_20261223_002840_255406.json"
REPORT = "corridor_compare_20261223_002900_418219.json"
SCORE_SHA = "43c89608c8337b9387370d9bd54c3a86638a9fc64905268aacd774e2e6240219"
AUDIT = "20261222_221752_131144"
PRIOR = "field_models_20261222_225509_416638.json"
TRANSFER = "transfer_20261222_231533_425891.json"


def inputs():
    root = session(SESSION)
    report = local(root/"diagnostics"/REPORT)
    require(sha(report) == SCORE_SHA, "unverified score")
    result = get(report)
    _, items, _, _, _, empty, provenance = verify(SESSION, PREDICTIONS, AUDIT, PRIOR, TRANSFER)
    require(result["blind_opened"] is False and result["development_only"] is True
            and result["accuracy_verified"] is False and result["inputs"] == provenance,
            "report mismatch")
    cases = {t["id"]: t for t in result["rows"]}
    require(len(cases) == 21 and len(empty) == 6 and set(cases) == set(items)-empty, "roster mismatch")
    return items, cases, result["summary"]


def brief(key, row, i):
    if row is None:
        return dict(index=i, ref=key[:7], partition="empty", route="empty", tier=0)
    return dict(index=i, ref=key[:7], partition=row["partition"], tier=row["tier_mm"],
                route=row["route"], object=row["object"],
                sides=bool(row["combined"]["pass_sides"]),
                worst=max(row["combined"]["rel_pct"][:3]) if "rel_pct" in row["combined"] else None)


def box(record, cam):
    if "dims" not in record:
        return None
    b = measure.geometry(record["dims"], record["corners"], cam, record["xyz"])
    require(all(np.allclose(b[k], record[k]) for k in ("left", "right", "rig_range_mm", "dims"))
            and record["accuracy_verified"] is False, "wrong projection")
    return dict(b, method=record.get("method", "other"))


def build_record(ident, row, frames, cam, candidate):
    require(data_hash(frames) == candidate["sensor_sha256"] and len(frames) == 8, "mixed observations")
    endpoint = frames[-1]
    raw = endpoint.tobytes()
    q, conf = endpoint["disp_q"], endpoint["conf"]
    info = dict(origin="development", live=False, cam=cam, frames=8, sample=ident,
                sensor_crc=zlib.crc32(raw), sensor_digest=candidate["sensor_sha256"][:12],
                trusted=float(reliable(q, conf).mean()*100.),
                invalid=float(((q == 0) | (q >= 6144)).mean()*100.),
                accuracy_verified=False, box=box(candidate["combined"], cam),
                prior=box(candidate["prior"], cam), elapsed_ms=candidate["combined"]["ms"],
                evidence={k: candidate[k].get("reason", "ok") for k in ("floor", "top", "walls", "combined")})
    if row:
        info["ruler"] = row["sides_mm"]
        info["compare"] = {k: row[k] for k in ["prior", "combined", "walls", "top", "single", "lines"]}
    return info, raw


def load():
    items, cases, summary = inputs()
    order = sorted(items, key=lambda k: (
        {"measured": 0, "earlier": 1, "empty": 2}[cases.get(k, {}).get("partition", "empty")],
        cases.get(k, {}).get("tier_mm", 0), k))
    names = {k: brief(k, cases.get(k), i) for i, k in enumerate(order)}
    table = {}
    base = session(SESSION)
    for seq in (groups(EARLY), bursts(base, "empty_ref"), bursts(base, "dev_tune")):
        for key, frames, cam in seq:
            require(key in items and key not in table, "unknown or repeated sample")
            table[key] = build_record(names[key], cases.get(key), frames, cam, items[key])
    require(set(table) == set(order), "incomplete development roster")
    index = dict(phase="ready", live=False, origin="development", summary=summary,
                 digest=SCORE_SHA[:12], items=list(names.values()))
    return index, tuple(table[k] for k in order)


class Catalog:
    def __init__(self):
        self.lock = threading.Lock()
        self.state = dict(phase="idle", live=False)
        self.payload = ()
        self.worker = None

    def index(self):
        with self.lock:
            if self.worker is None:
                self.state = dict(phase="loading", live=False)
                self.worker = threading.Thread(target=self._read, name="history", daemon=True)
                self.worker.start()
            return self.state

    def _read(self):
        try:
            state, payload = load()
            with self.lock:
                self.state, self.payload = state, payload
        except Exception:
            import traceback
            traceback.print_exc()
            with self.lock:
                self.state = dict(phase="unavailable", live=False)
                self.payload = ()

    def entry(self, i):
        with self.lock:
            if type(i) is int and 0 <= i < len(self.payload):
                return self.payload[i]
        return dict(error="no_case"), None


if __name__ == "__main__":
    from geometry_v11.dashboard import encode
    cv2.setNumThreads(1)
    start = time.perf_counter()
    data, packets = load()
    encode(data)
    for i, (meta, raw) in enumerate(packets):
        encode(meta)
        require(len(raw) == 640*480*7 and zlib.crc32(raw) == meta["sensor_crc"]
                and meta["sample"]["index"] == i and not meta["live"], "display integrity")
    print("PASS", len(packets), "verified examples",
          sum(m["box"] is not None for m, _ in packets), "models", round(time.perf_counter()-start, 2), "s")
