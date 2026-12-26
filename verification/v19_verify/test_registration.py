"""Reacquisition and impostor controls; no artificial translations count as real motion."""
import argparse
from collections import Counter, defaultdict
from pathlib import Path
from time import perf_counter

from dev_roll import ROOT, np, path, require, read, samples, save, sha256, summary, version
from geometry_v11 import measure
from geometry_v11.joint import current
from geometry_v11.optics import native
from geometry_v11.v19.lock import Lock


def slide(plane, dx, dy):
    out = np.zeros_like(plane)
    h, w = out.shape
    out[max(0, dy):h+min(0, dy), max(0, dx):w+min(0, dx)] = (
        plane[max(0, -dy):h-max(0, dy), max(0, -dx):w-max(0, dx)])
    out.flags.writeable = False
    return out


def fixture(pack):
    """Recreate both anchors from the very same geometry and exposure set."""
    for token, raw, cam in samples():
        row = pack["rows"][token]
        seed = row["auto"]
        if "dims" not in seed:
            yield measure.planes(raw[-1]), None, None, None
            continue
        floor = row["trace"].get("floor", row["trace"].get("walls"))
        chart = native.Chart((floor["normal"], floor["height_mm"]), cam)
        ev = native.Evidence(raw)
        engine = current.Refit(chart, ev.eyes, *ev.observed, seed)
        yield measure.planes(raw[-1]), raw, engine, Lock(
            engine, ev.eyes, differential=pack.get("mode") == "refine", stable=ev.observed[1])


class Cases:
    def __init__(self):
        self.counts = defaultdict(Counter)
        self.times = defaultdict(list)
        self.diff = defaultdict(list)

    def check(self, label, solver, data, base=None, shift=(0, 0)):
        t = perf_counter()
        try:
            box = solver.update(data[:2], data[2], data[3])
        except measure.NUMERIC as e:
            self.counts[label][str(e)[:64]] += 1
            return None
        self.times[label].append(1000.*(perf_counter()-t))
        self.counts[label]["ok"] += 1
        require(box["fresh"] and not box["accuracy_verified"] and
                np.count_nonzero(box["evidence"]["measured"]) >= 2 and
                box["evidence"]["native_px"] < .30 and box["evidence"]["contour_px"] < .82,
                "unsupported current solution")
        if base is not None:
            a = np.asarray(box["dims"])
            delta = np.max(abs(a/base["dims"]-1.))*100
            repro = np.linalg.norm(np.asarray(box["left"])-base["left"]-shift, axis=1).max()
            self.diff[label].append([float(delta), float(repro)])
        return box

    def report(self):
        output = {}
        for label, counts in self.counts.items():
            d = self.diff[label]
            quant = summary(self.times[label])
            output[label] = dict(total=sum(counts.values()), accepted=counts["ok"], reasons=dict(counts),
                                 ms=quant, max_side_delta_pct=summary([x for x, _ in d]),
                                 reprojection_delta_px=summary([y for _, y in d]))
            print(label, counts["ok"], sum(counts.values()), quant)
        return output


def run(filename):
    pack = read(filename)
    if pack["type"] == "v19_auto_development":
        from auto_roll import sources
        mode = pack["mode"]
        identity = sources(mode)
        require(pack["board"] is False and pack["blind"] is False and
                pack["development_only"] is True and
                all(identity.get(k) == v for k, v in pack["source"].items()) and
                all(pack["source"].get("software/host_pc/geometry_v11/v19/"+s+".py")
                    for s in ("acquire", "lock", "session", "tracked_fit")), "stale roll")
    else:
        mode = "seed"
        require(pack["type"] == "dev_prediction" and
                pack["source"] == version(Path(__file__).with_name("fit.py")), "stale prediction")
        identity = version(Path(__file__))
    bank = []
    cases = Cases()
    for last, raw, old, new in fixture(pack):
        bank.append((last, old, new))
        if new is None:
            continue
        for frame in raw:
            data = measure.planes(frame)
            for label, engine in (("legacy", old), ("lock", new)):
                cases.check(label+"_reused", engine, data)
    for i, (data, old, new) in enumerate(bank):
        if not new:
            continue
        base = cases.check("unchanged", old, data)
        for dx, dy in [(n*s, 0) for n in (1, 2, 3, 4, 6, 8, 16) for s in (-1, 1)]+[(3, 3), (-3, -3)]:
            moved = tuple(slide(plane, dx, dy) for plane in data)
            for label, engine in (("legacy", old), ("lock", new)):
                tag = "diagonal" if dy else str(abs(dx))
                cases.check(label+"_"+tag, engine, moved, base, (dx, dy))
        for j, (other, _, _) in enumerate(bank):
            if i == j:
                continue
            for key, bad in (("wrong_scene", other), ("wrong_q6", data[:2]+other[2:]),
                             ("wrong_eyes", other[:2]+data[2:]),
                             ("wrong_right", (data[0], other[1], *data[2:]))):
                cases.check(key, new, bad)
    stats = cases.report()
    if pack["type"] == "v19_auto_development":
        require(identity == sources(mode), "mixed sources")
    else:
        require(identity == version(Path(__file__)), "mixed sources")
    identity[Path(__file__).relative_to(ROOT).as_posix()] = sha256(Path(__file__).read_bytes()).hexdigest()
    save("auto_registration", dict(type="controlled_pixel_shift", independent_exposures=False,
                                  mode=mode, anchor_sha256=sha256(path(filename).read_bytes()).hexdigest(),
                                  board=False, blind=False, source=identity, results=stats))
    require(stats["lock_reused"]["accepted"] >= stats["legacy_reused"]["accepted"], "static regression")
    require(stats["lock_3"]["total"] >= 38 and stats["lock_3"]["accepted"] >= 32, "limited recovery")
    require(stats["lock_16"]["accepted"] == 0, "beyond trust region")
    for label in ("wrong_scene", "wrong_q6", "wrong_eyes", "wrong_right"):
        require(stats[label]["total"] >= 494 and stats[label]["accepted"] == 0, label)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("seal")
    run(parser.parse_args().seal)
