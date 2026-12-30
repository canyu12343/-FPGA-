"""Re-use sealed, automatic Q6 visits. Do not reopen the synthetic owner."""

from argparse import ArgumentParser
from pathlib import Path
from zlib import crc32
import sys
import json

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent / "roof_edges")]
import roof_fit as baseline
from stop_change import profiles
from ledger import mr, np, ensure, frozen, path, output, save, unchanged
from geometry_v11.v20 import early_solver, floor_anchor, hd


def sources():
    files = baseline.versions()
    files.update(
        baseline.seq.ledger.versions(
            Path(__file__), HERE / "grade_floor.py", Path(profiles.__file__)
        )
    )
    return files


def provenance(parent, seal):
    doc = frozen(path(output(parent), "counterfactual.json"), seal)
    unchanged(doc["versions"])
    ensure(
        doc["synthetic"] and not doc["publish"] and not doc["identity"],
        "synthetic_only",
    )
    _, ref, scan, meta = baseline.verify(doc["planar"], doc["planar_sha"])
    ensure(
        doc["source"] == meta["source"] and ref["counts"] == [11, 11, 11],
        "incompatible_source",
    )
    return doc, ref, scan, meta


def observe(doc, ref, scan, meta):
    visits = []
    supports = []
    for generation, cam, first in profiles.selected(ref["scan"], ref["scan_sha"]):
        ensure(
            generation == len(visits) + 1 and cam == meta["cam"], "mixed_observation"
        )
        # Use the sealed missing-only intervention. The pilot never accesses
        # a different angle before observing a previous one.
        visit, _, _ = baseline.acquire(first, cam, primary=True)
        visits.append(visit)
        supports.append(floor_anchor.sample(first, visit))
        del first
    original = early_solver.freeze(visits, confirmed=True, same_support=True)
    ensure(
        original.payload.decode() == doc["arms"]["rescue"]["frozen"], "changed_baseline"
    )
    return floor_anchor.estimate(visits, original, supports)


def final_three(scan, meta):
    """Read only the three withheld native tails for each stance, after fit."""
    folder, _, start, doc, _ = mr.receipt(scan["suite"], scan["source"])
    seen = set()
    for e in scan["session"]["events"]:
        ensure(e["last"] == e["first"] + 10 and not e["incomplete"], "incomplete_tail")
        group = []
        for i in range(e["first"] + 7, e["last"]):
            slot, idx = divmod(i, mr.N)
            if slot not in seen:
                mr.verify_slot(folder, slot, start, doc["slots"][slot])
                seen.add(slot)
            with path(mr.location(folder, slot), "stream.bin").open("rb") as f:
                n = mr.W * mr.H * 7
                f.seek(idx * n)
                data = f.read(n)
            ensure(
                len(data) == n and crc32(data) == meta["native_crc"][i], "invalid_tail"
            )
            image = np.frombuffer(data, mr.wire.DTYPE).reshape(mr.H, mr.W)
            # The native seven-byte layout also carries STILL diagnostics.
            # Match in_motion.predict precisely: immutable Q6 and 3 LIVE
            # flag bits, without references to native pixels or raw flags.
            flags = image["conf"] & mr.wire.CONF_LIVE
            group.append((
                np.frombuffer(image["disp_q"].tobytes(), np.uint16).reshape(image.shape),
                np.frombuffer(flags.tobytes(), np.uint8).reshape(image.shape),
            ))
        ensure(len(group) == 3, "missing_tail")
        yield group


def run(parent, seal, target):
    ensure("movie_stage" not in sys.modules and sys.dont_write_bytecode, "not_isolated")
    doc, ref, scan, meta = provenance(parent, seal)
    files = sources()
    fit = observe(doc, ref, scan, meta)
    check = floor_anchor.review(fit, list(final_three(scan, meta)), independent=True)
    ensure(
        hd._plain(check["original"]) == doc["arms"]["rescue"]["review"],
        "changed_base_review",
    )
    ensure("movie_stage" not in sys.modules, "unexpected_owner")
    unchanged(files)
    row = dict(
        parent=parent,
        sha=seal,
        versions=files,
        source=doc["source"],
        proposed=fit.proposed,
        scale=fit.scale,
        reason=fit.reason,
        plan=fit.plan.payload.decode(),
        review=check,
        audit=fit.audit,
        synthetic=True,
        publication=False,
        blind=False,
        physical=False,
    )
    print("SCALE", fit.proposed, fit.reason, fit.scale, check["used"], check["reason"])
    print(
        "FLOOR",
        target,
        save(output(target, create=True), "prediction.json", hd._plain(row)),
    )


if __name__ == "__main__":
    parser = ArgumentParser()
    for name in ("parent", "seal", "target"):
        parser.add_argument(name)
    run(**vars(parser.parse_args()))
