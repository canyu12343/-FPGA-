"""Compare the installed E99 wall kernel with the original on identical E97 windows.

Only authorised anonymous development windows. No scorer, labels or image writes.
A successful run checks *all* raw candidate bytes and checkpoint order and
binds the final decision to a separately sealed historical control.
"""
from argparse import ArgumentParser
from hashlib import sha256
import json
from pathlib import Path
from statistics import median
import sys

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent/"recovery_match"), str(HERE.parent)]
from rim_accelerate import budget
if __name__ == "__main__":
    budget.LIMIT = 275*budget.MIB
    budget.reserve()
import predict_pairs as p
from geometry_v11.v20.reentry import rim_native

ORIGINAL = "44c162decaf3001682bcd291a5910a16c8ab333474c47f89ee48355b613f47b9"
need = p.d.require


class Product:
    def __init__(self):
        self.lib = rim_native.load()

    def accepts(self, kind, chart, inputs, kernels, native):
        return kind == "rim" and native and self.lib.identity == rim_native.identity()

    def compute(self, *args):
        return p.pn._compute(*args, rim=self.lib)


def sources():
    return sha256(p.payload([p.version(), sha256(Path(__file__).read_bytes()).hexdigest(),
                              rim_native.identity(), p.d.np.__version__])).hexdigest()


def study(label):
    p.reserve()
    path = p.folder(label)
    path.mkdir(parents=True, exist_ok=True)
    need(not (path/"comparison.json").exists(), "done")
    anchor = (p.folder("dev_a")/"prediction.json").read_bytes()
    need(sha256(anchor).hexdigest() == ORIGINAL, "changed_historical_control")
    frozen = json.loads(anchor)
    need(frozen["development_only"] and frozen["held_out"] is False and
         frozen["epoch"] == 97 and frozen["ref"] == p.PIN, "control_scope")
    source, kernels, worker = sources(), p.cold_math.load(), Product()
    need(p.native.connect() and p.cold_kernel.library() and kernels, "native_required")
    p.publish(path/"start.json", dict(version=source, dll=worker.lib.identity,
              reference=ORIGINAL, same_inputs=True, backend="rim_native_only"))
    pairs, observed = [], []
    for i, (key, frames, cam) in enumerate(p.observations.samples()):
        budget.check()
        need(p.observations.ungraded() and len(frames)==8 and key not in observed and
             key in frozen["rows"] and key == p.d.digest(frames), "unknown_exposure")
        observed.append(key)
        ref = frozen["rows"][key]["two_walls"]
        original = frozen["summary"][key]["two_walls"]
        dest = path/f"case{i:02d}.json"
        if not dest.exists():
            comp = p.Compare(worker, kernels, i % 2 == 1)
            value, timing = p.arm(frames, cam, comp, False)
            need(p.payload(value) == p.payload(ref), "final_decision_changed")
            need(p.d.digest(frames) == key, "input_changed")
            p.publish(dest, dict(source=source, index=i, key=key, timing=timing,
                                 decision=sha256(p.payload(value)).hexdigest()))
            print("matched", i+1, flush=True)
        item = json.loads(dest.read_bytes())
        need(item["index"] == i and item["source"] == source and item["key"] == key
             and item["decision"] == sha256(p.payload(ref)).hexdigest(), "invalid_case")
        t = item["timing"]
        need(all(t.get(k) == original.get(k) for k in
                 ("exact", "checks", "candidates", "floor", "sides", "lid")), "changed_comparison")
        if t.get("exact"):
            need(t["first"] == ("fast" if i % 2 else "original") and
                 min(t["fast_ms"], t["original_ms"]) > 0., "timing")
            pairs.append(t)
        del frames
    need(len(observed) == 27 and set(observed) == set(frozen["rows"]) and
         len(pairs) == 24 and sources() == source and p.observations.ungraded(), "incomplete")
    saved = [1-t["fast_ms"]/t["original_ms"] for t in pairs]
    stats = dict(exact=len(pairs), compared=len(observed), faster=sum(x > 0 for x in saved),
                 original_ms=median(t["original_ms"] for t in pairs),
                 product_ms=median(t["fast_ms"] for t in pairs),
                 paired_gain_pct=100*median(saved), peak=budget.check())
    stamps = [sha256((path/f"case{i:02d}.json").read_bytes()).hexdigest() for i in range(27)]
    seal = p.publish(path/"comparison.json", dict(source=source, dll=worker.lib.identity,
                     reference=ORIGINAL, control="two_walls", development_only=True,
                     accuracy_verified=False, hardware_fps=False, stats=stats, parts=stamps))
    print("SEALED", seal, stats)


if __name__ == "__main__":
    ap = ArgumentParser(description=__doc__)
    ap.add_argument("label")
    study(**vars(ap.parse_args()))
