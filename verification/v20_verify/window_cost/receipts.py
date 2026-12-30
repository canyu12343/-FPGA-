"""Permit exactly two local scalar receipts, with their published SHA-256."""
from hashlib import sha256
import json
from pathlib import Path
import sys

from bounded import peak, require

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
SEALS = {
    "compact_run2": "60963365608f67787ee0753565c9d5e47c24bb379bb583d6e783f9447238bc5c",
    "batch_first": "23f4188f3d927868e01c033685c5ec6eecae8f0e995b9b45f6a35f8213970c69",
}

# Only the pure functions are used. The original CLI imports the movie reader.
sys.path.insert(0, str(HERE.parent / "early_review"))
import completions
sys.path.pop(0)
require(Path(completions.__file__).resolve() == HERE.parent / "early_review/completions.py",
        "wrong_clock")


def read(label):
    peak()
    require(label in SEALS, "unknown_receipt")
    file = ROOT / ".sim_out/v20/in_motion" / label / "live.json"
    require(file.resolve(strict=True) == file and file.is_file(), "indirect_receipt")
    with file.open("rb") as source:
        raw = source.read(512*1024+1)
    return _decode(label, raw)


def _decode(label, raw):
    require(len(raw) <= 512*1024 and sha256(raw).hexdigest() == SEALS[label], "receipt_binding")
    return json.loads(raw)


def verify(data, label):
    require(label in SEALS and data["blind"] is False and data["physical"] is False
            and data["diagnostic_only"] is True and data["rtl_continuous"] is False
            and data["reference_roundtrips"] == 605, "unexpected_scope")
    require(all(data["comparison"][k] is True for k in ("identical", "same_plan", "selection")),
            "comparison")
    audit = completions.audit(data)
    journal = data["journal"]
    if label == "compact_run2":
        require(audit == data["receipts"] and len(journal["wire_s"]) == 605,
                "changed_receipts_or_wire")
    else:
        require("receipts" not in data and "wire_s" not in journal, "changed_batch_layout")
    book = journal["book"]
    events = data["hands_free"]["session"]["events"]
    require(not book["abort"] and book["joint"]["plan"] == data["frozen"]
            and len(book["visits"]) == len(events) == len(data["audit"]) == 3, "visit_count")
    for i, (visit, event, row) in enumerate(zip(book["visits"], events, data["audit"]), 1):
        require(visit["generation"] == event["generation"] == i
                and visit["first"] == event["first"] == row["first"]
                and event["seal"] < event["retired"] <= 605
                and visit["released_s"] <= row["start"] <= visit["start_s"]
                <= visit["end_s"] <= row["ready"], "burst_clock")
    return audit
