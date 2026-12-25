"""Independent receiver evidence for the recorded E97 development sessions.

Never issue a network read here. The live process may be running different
firmware. Each recorded exposure still needs the original E97 calibration,
FPGA metadata, pixel CRC and a match to the sealed prediction roster.
"""
from functools import lru_cache
import hashlib
from dev_pixels import RESULTS, get, sha, require
from field_receipts import session, local
from hallway_replay import recover, verify, indices, excluded_empty, field, m
from live_binding import decode

EARLY = "hallway_20261222_192705"
SESSION = "hallway_20261222_203309"
STATION = "optics_20261222_230303_016024"
PROOF = "e0336c019cd47f333afac79a2b741948450e7adbd60198f2e9d11f0ec6b9140b"


@lru_cache(maxsize=1)
def station():
    path = local(RESULTS/STATION/"summary.json")
    require(sha(path) == PROOF, "missing recorded receiver proof")
    record = get(path)
    binding, geom, grid = decode(record["binding"]["wired"])
    require(binding == record["binding"] and binding["epoch"] == 97 and
            record["hardware_matches"] and not record["hardware_errors"] and
            record["matched"] == record["validated"] >= 120 and
            hashlib.sha256(grid).hexdigest() == binding["grid"], "wrong archive calibration")
    _, cal = field.manifest()
    return geom.wire, m.camera(geom), indices(grid), cal["fit_sha256"]


def bursts(folder, branch):
    require(branch in ("empty_ref", "dev_tune") and
            folder in (session(SESSION), session(EARLY)), "not a public development split")
    folder = local(folder/branch)
    require(folder.is_dir(), "missing development split")
    wire, cam, maps, pair = station()
    for path in sorted(folder.iterdir()):
        if not path.is_dir():
            continue
        group = local(path)
        require(group.resolve() == group and group.parent == folder, "invalid recording path")
        meta = get(local(group/"meta.json"))
        if folder.parent.name == EARLY and meta["quality"]["strict_still"] is not True:
            continue
        meta, key = verify(group)
        if excluded_empty(group, meta, key):
            continue
        require(meta["quality"]["strict_still"] is True and meta["native"] and
                meta["camera"] == cam and meta["expected_pair_sha256"] == pair and
                len(meta["exposures"]) == 8 and
                all(e["frame"]["cal"] == wire.calib_id and e["frame"]["epoch"] == wire.epoch
                    for e in meta["exposures"]), "other calibration or movement")
        yield key, list(recover(group, meta, maps)), dict(cam)


def groups(name):
    require(name == EARLY, "not the earlier stationary batch")
    for split in ("empty_ref", "dev_tune"):
        yield from bursts(session(name), split)
