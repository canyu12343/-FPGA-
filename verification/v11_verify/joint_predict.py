"""Predict development bursts without accessing the score table."""
import time
from dev_pixels import ROOT, Path, cv2, sha, store, stamp, require
from field_receipts import session, local
from studio_archive import bursts, groups
import field_lab_predict as previous
from geometry_v11 import field_solve
from geometry_v11.joint import inference

SESSION = "hallway_20261222_203309"
EARLY = "hallway_20261222_192705"
METHODS = ("previous", "top", "facets", "unassisted", "adjusted", "conservative", "combined")


def versions():
    engine = ROOT/"software/host_pc/geometry_v11/joint"
    core = ("__init__", "lines", "bundle", "uprights", "facets", "inference")
    return dict(previous=previous.versions(), runner=sha(Path(__file__)),
                archive=sha(Path(__file__).with_name("studio_archive.py")),
                engine={key: sha(engine/(key+".py")) for key in core})


def roster():
    base, earlier = session(SESSION), session(EARLY)
    refs = {}
    for folder in (earlier, base):
        for key, frames, cam in bursts(folder, "empty_ref"):
            require(key not in refs, "duplicate reference")
            refs[key] = (field_solve.Background(frames, cam), folder)
    require(len(refs) == 6, "incomplete control bank")
    for sources, folder in ((groups(EARLY), earlier),
                            (bursts(base, "empty_ref"), base), (bursts(base, "dev_tune"), base)):
        for key, frames, cam in sources:
            bank = [ref for k, (ref, origin) in refs.items()
                    if k != key and (folder == base or key in refs or origin == earlier)]
            yield key, frames, cam, bank


def predict():
    cv2.setNumThreads(1)
    pre = versions()
    rows = {}
    start = time.monotonic()
    for key, frames, cam, references in roster():
        require(key not in rows and len(frames) == 8 and all(not f.flags.writeable for f in frames),
                "repeated or mutable record")
        digest = previous.first.data_hash(frames)
        values = inference.run(frames, cam, references)
        require(digest == previous.first.data_hash(frames), "pixel change")
        rows[key] = dict(values, sensor_sha256=digest)
        print(len(rows), key[:7], round(values["ms"]),
              *[k for k in METHODS if "dims" in values[k]], flush=True)
    require(len(rows) == len({row["sensor_sha256"] for row in rows.values()}) == 27, "roster")
    require(versions() == pre, "algorithm changed during comparison")
    target = local(session(SESSION)/"diagnostics"/("joint_fit_"+stamp()+".json"))
    digest = store(target, dict(source=pre, methods=METHODS, rows=rows, development_only=True,
                                accuracy_verified=False, blind_opened=False))
    store(local(target.with_suffix(".seal.json")), dict(sha256=digest, methods=METHODS))
    print(target.name, digest, round(time.monotonic()-start, 1), flush=True)


if __name__ == "__main__":
    predict()
