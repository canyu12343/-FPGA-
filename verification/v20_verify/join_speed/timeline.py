"""Strictly nested measurements from the already published eight numeric trials."""
from hashlib import sha256
import json
from pathlib import Path
import sys
from statistics import median

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from join_speed import guard
from reacquire_window import timing


def values():
    # Validate all previous ordering, source and trigger checks before
    # reporting fields not included in the compact CSV table.
    table = timing.project()
    if table != (timing.HERE/"observed.csv").read_text(encoding="ascii"):
        raise RuntimeError("cohort changed")
    compact = timing.read(table)
    source = HERE.parents[2]/".sim_out/v19"/(timing.SOURCE+".json")
    blob = source.read_bytes()
    if sha256(blob).hexdigest() != timing.DIGEST:
        raise RuntimeError("source changed")
    rows = []
    for sample, trial in zip(compact, json.loads(blob)["trials"], strict=True):
        stages = trial["initialization"]["attempts"][-1]["stages_ms"]
        confirm, review = stages["confirm"], stages["review"]
        restore, tracker = stages["slot_restore"], stages["tracker"]
        if not (0 < stages["half_check"] <= confirm and 0 < stages["review_half_check"] <= review):
            raise RuntimeError("missing remeasurement")
        outside = stages["process_fit"]-stages["evidence"]-stages["floor"]-stages["parallel_elapsed"]
        if outside+.004 < confirm+review:
            raise RuntimeError("bad nesting")
        rows.append(dict(confirm=confirm, review=review, restore=restore, tracker=tracker,
                         reviewed=confirm+review, receiver=restore+tracker,
                         verify_install=confirm+review+restore+tracker,
                         fit_unassigned=outside-confirm-review,
                         no_receiver=sample["to_vote"]-restore-tracker))
    return rows


if __name__ == "__main__":
    guard.reserve()
    data = values()
    print("stage min median max (ms)")
    for key in data[0]:
        series = [row[key] for row in data]
        print(key, *(round(f(series), 4) for f in (min, median, max)))
    print(guard.check())
