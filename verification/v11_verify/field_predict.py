"""Blind-free real development replay. Pass no tape metadata into any estimator."""
import argparse
from collections import Counter
import time
import hashlib
import platform
import scipy
from dev_pixels import ROOT, Path, cv2, np, sha, stamp, store, require
from field_registration import bursts
from field_receipts import session, local
import field_terminal_predict as previous
from geometry_v11 import field_solve as wall, field_lid as lid, measure as m


EXPERIMENT = ("wall", "lid", "combined")
METHODS = previous.METHODS+EXPERIMENT


def versions():
    files = list((ROOT/"software/host_pc/geometry_v11").glob("*.py"))
    files.extend(Path(__file__).with_name(s+".py") for s in (
        "field_registration", "field_receipts", "hallway_audit", "hallway_replay", "dev_pixels"))
    return dict(baseline=previous.versions(),
                scripts={p.relative_to(ROOT).as_posix(): sha(p) for p in [*files, Path(__file__)]},
                python=platform.python_version(), numpy=np.__version__,
                opencv=cv2.__version__, scipy=scipy.__version__)


def data_hash(frames):
    h = hashlib.sha256()
    for item in frames:
        h.update(item.tobytes())
    return h.hexdigest()


def record(fn):
    start = time.perf_counter()
    try:
        box, proof = fn()
    except m.NUMERIC as exc:
        item = dict(reason=str(exc)[:100])
    else:
        require(box["accuracy_verified"] is False, "unearned promotion")
        item = dict(box, evidence=proof)
    return dict(item, ms=round(1.e3*(time.perf_counter()-start), 3))


def select(walls, roof):
    """A fixed policy on geometric evidence only. No per-case supervision."""
    candidates = [(method, row) for method, row in (("wall", walls), ("lid", roof))
                  if "dims" in row]
    ms = round(walls["ms"]+roof["ms"], 3)
    if not candidates:
        return dict(reason="no_observable_cuboid", ms=ms)
    if len(candidates) == 2:
        diff = np.max(abs(np.asarray(walls["dims"])/roof["dims"]-1.))
        if diff > .06:
            return dict(reason="independent_fits_disagree", ms=ms)
    name, row = candidates[0]
    return dict({k: v for k, v in row.items() if k != "evidence"}, method=name, ms=ms)


def evaluate(frames, cam, backgrounds):
    start = data_hash(frames)
    for frame in frames:
        frame.flags.writeable = False
    row = previous.compare(frames, cam)
    row["wall"] = record(lambda: wall.solve(frames, cam, backgrounds))
    row["lid"] = record(lambda: lid.solve(frames, cam))
    row["combined"] = select(row["wall"], row["lid"])
    require(data_hash(frames) == start, "modified sensor input")
    return dict(sensor_sha256=start, **row)


def predict(folder, blank_folder):
    base, other = session(folder), session(blank_folder)
    require(base != other, "duplicate empty source")
    cv2.setNumThreads(1)
    source = versions()
    blanks, rows = {}, {}
    empty = [packet for directory in (other, base)
             for packet in bursts(directory, "empty_ref")]
    for key, frames, cam in empty:
        require(key not in blanks, "duplicate empty")
        blanks[key] = wall.Background(frames, cam)

    def replay(seq):
        for key, frames, cam in seq:
            require(key not in rows, "duplicate record")
            # Also exclude identical pixels under a different metadata hash.
            sig = data_hash(frames)
            require(not any(t["sensor_sha256"] == sig for t in rows.values()),
                    "duplicate hardware burst")
            bank = [v for k, v in blanks.items() if k != key]
            rows[key] = evaluate(frames, cam, bank)
            status = [k for k in METHODS if "dims" in rows[key][k]]
            print(key[:9], " ".join(status) or "rejected", flush=True)

    replay(empty)
    replay(bursts(base, "dev_tune"))
    require(len(rows) > len(blanks) > 0 and versions() == source, "incomplete or changed source")
    path = local(base/"diagnostics"/("field_models_"+stamp()+".json"))
    digest = store(path, dict(versions=source, methods=METHODS, rows=rows, blanks=sorted(blanks),
                       development_only=True, blind_opened=False, accuracy_verified=False))
    store(local(path.with_suffix(".seal.json")), dict(sha256=digest, methods=METHODS))
    count = Counter(k for v in rows.values() for k in METHODS if "dims" in v[k])
    print(dict(count))
    print(path.name, digest)
    return path


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder")
    cli.add_argument("blank_folder")
    predict(**vars(cli.parse_args()))
