"""Controlled replay. The estimator only receives immutable pixels and the camera.

No live device, automatic downloads, archive selection flags or image export.
Scoring is a separate process. Filenames and group metadata are not inputs to fit.
"""
from pathlib import Path
from datetime import datetime
from hashlib import sha256
import json
import os
import re
import sys

ROOT = Path(__file__).resolve().parents[2]
for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
    os.environ[key] = "1"
sys.path.insert(0, str(ROOT/"verification/v11_verify"))
sys.path.insert(0, str(ROOT/"software/host_pc"))
from dev_pixels import cv2, np

cv2.setNumThreads(1)
OUT = ROOT/".sim_out/v19"
DRIVER = ROOT/"verification/v19_verify"
CORE = ROOT/"software/host_pc/geometry_v11"


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def path(name):
    require(bool(re.fullmatch(r"[A-Za-z0-9_-]+\.json", name)), "bad run name")
    f = OUT/name
    require(f.resolve() == f, "redirected result")
    return f


def plain(a):
    if isinstance(a, np.ndarray):
        return a.tolist()
    if isinstance(a, np.generic):
        return a.item()
    raise TypeError(type(a).__name__)


def save(stem, record):
    when = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    f = path(stem+"_"+when+".json")
    payload = json.dumps(record, allow_nan=False, default=plain, sort_keys=True,
                         separators=(",", ":")).encode("ascii")
    f.parent.mkdir(parents=True, exist_ok=True)
    with f.open("xb") as stream:
        stream.write(payload)
    seal = sha256(payload).hexdigest()
    with f.with_suffix(".sha256").open("x", encoding="ascii") as stream:
        stream.write(seal+"\n")
    print("SAVED", f.name, seal, flush=True)
    return f.name


def read(name):
    f = path(name)
    tag = f.with_suffix(".sha256")
    require(tag.resolve() == tag, "redirected digest")
    data = f.read_bytes()
    require(sha256(data).hexdigest() == tag.read_text("ascii").strip(), "receipt changed")
    return json.loads(data)


def version(*extra):
    # Freeze all production geometry modules and the capture reader. The grader
    # has its own source identity and cannot supply fitting parameters.
    source = {Path(__file__), *extra}
    for ext in ("*.py", "*.cpp"):
        source.update(CORE.rglob(ext))
    source.update(ROOT/"verification/v11_verify"/(s+".py") for s in
                  ("studio_archive", "studio_batch", "hallway_replay", "dev_pixels"))
    return {p.relative_to(ROOT).as_posix(): sha256(p.read_bytes()).hexdigest()
            for p in sorted(source)}


def digest(frames):
    h = sha256()
    for f in frames:
        require(not f.flags.writeable and f.shape == (480, 640) and
                f.itemsize == 7 and f.flags.c_contiguous, "unexpected frame")
        h.update(f)
    return h.hexdigest()


def samples():
    import studio_batch as archive
    def take(_, raw, cam):
        require(len(raw) == 8 and set(cam) ==
                {"fx", "fy", "cx", "cy", "baseline_mm", "d_cx"}, "sensor interface")
        return tuple(raw), dict(cam)
    seen = set()
    for _, (frames, camera) in archive.load_packets(take):
        token = digest(frames)
        require(token not in seen, "duplicate exposure group")
        seen.add(token)
        yield token, frames, camera
        require(digest(frames) == token, "mutation")
    require(len(seen) == 27, "incomplete development roll")


def summary(t):
    return np.round(np.percentile(t, [50, 90, 95, 100]), 3).tolist() if len(t) else []
