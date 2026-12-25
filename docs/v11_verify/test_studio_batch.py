"""Offline startup checks, including an optional byte-for-byte reference pass."""
import argparse
import hashlib
import time
from unittest.mock import patch

from dev_pixels import cv2, np, require
from geometry_v11.dashboard import encode
from hallway_replay import linear
import ground_history
import studio_archive
import studio_batch
import studio_history


def kernels():
    # Include exact half-way rounding ties, boundaries and every Q4 phase.
    rng = np.random.default_rng(61771)
    y, x = np.indices((256, 256), dtype=np.int32)
    u, v = x % 16, y % 16
    valid = np.ones(x.shape, dtype=bool)
    valid[0, :] = valid[:, 0] = False
    maps = [(valid, (x, y, u, v))]*2
    xy, fraction = studio_batch.remap_tables(maps)[0]
    for k in range(12):
        image = rng.integers(0, 256, (257, 257), dtype=np.uint8)
        if k == 0:
            image.fill(0)
            image[:, 1::2] = 1
        expected = np.where(valid, linear(image, x, y, u, v), 0)
        actual = cv2.remap(image, xy, fraction, cv2.INTER_LINEAR,
                           borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        require(np.array_equal(expected, actual), "Q4 interpolation mismatch")
    print("PASS Q4 interpolation, zero border and ties", 12*x.size)


def reference(prepare):
    station = studio_archive
    root = station.session(station.SESSION)
    for seq in (station.groups(station.EARLY), station.bursts(root, "empty_ref"),
                station.bursts(root, "dev_tune")):
        for key, frames, cam in seq:
            yield key, prepare(key, frames, cam)


def packets(loader):
    before = time.perf_counter()
    with patch.object(studio_history, "load_packets", loader):
        index, data = ground_history.load()
    elapsed = time.perf_counter()-before
    require(len(data) == 27 and index["origin"] == "development" and not index["live"], "roster")
    digest = hashlib.sha256(encode(index))
    for i, (meta, raw) in enumerate(data):
        require(meta["sample"]["index"] == i and not meta["live"] and
                len(raw) == 640*480*7, "record")
        digest.update(encode(meta))
        digest.update(raw)
    print(loader.__name__, round(elapsed, 3), "s", digest.hexdigest())
    return digest.digest()


def fault():
    # Alter only a local RAM copy, never a file or a measurement.
    group, _ = next(studio_batch.approved_groups())
    meta, _ = studio_archive.verify(group)
    tables = studio_batch.remap_tables(studio_archive.station()[2])
    read = studio_batch.read_checked

    def damaged(*args):
        blob = read(*args)
        return bytes([blob[0] ^ 1])+blob[1:] if args[1].endswith(".bin") else blob

    with patch.object(studio_batch, "read_checked", damaged):
        try:
            next(studio_batch.restore(group, meta, tables))
        except (ValueError, RuntimeError, AssertionError) as exc:
            require("seven-byte pixel CRC mismatch" in str(exc), "unexpected rejection")
        else:
            raise AssertionError("bad frame accepted")
    print("PASS modified Q6 rejected")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--compare", action="store_true")
    args = parser.parse_args()
    cv2.setNumThreads(1)
    kernels()
    fast = packets(studio_batch.load_packets)
    fault()
    if args.compare:
        studio_archive.station.cache_clear()
        require(fast == packets(reference), "changed archive")
        print("PASS same roster, measurements, evidence and all 27 endpoint packets")
