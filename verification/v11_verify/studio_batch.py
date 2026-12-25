"""Bounded in-memory decode for the two E97 development sessions.

The audited scalar implementation (hallway_replay) stays independent. Only
the rectified luma is recomputed. Disparity and confidence remain the original
board bytes. Nothing is published until the entire catalogue passes.
"""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import os
import zlib

from dev_pixels import cv2, np, require
from hallway_replay import DTYPE, EYES
import studio_archive as archive


def remap_tables(maps):
    # The grid is Q4. OpenCV's fixed bilinear table uses 32 bins per axis.
    # Each phase is exactly even. (-1,-1) at zero phase produces a zero border.
    result = []
    for valid, (x, y, u, v) in maps:
        xy = np.stack([x, y], axis=-1).astype(np.int16)
        phase = (2*u + 64*v).astype(np.uint16)
        xy[~valid] = -1
        phase[~valid] = 0
        xy.flags.writeable = phase.flags.writeable = False
        result.append((xy, phase))
    require(len(result) == 2, "stereo grid")
    return tuple(result)


def read_checked(group, name, digest):
    data = archive.local(group/name).read_bytes()
    require(sha256(data).hexdigest() == digest, "record changed after verification")
    return data


def restore(group, meta, tables):
    require(len(meta["native"]) == len(meta["exposures"]) == 8, "hardware exposure count")
    for i, item in enumerate(meta["exposures"]):
        frame = np.empty((480, 640), dtype=DTYPE)
        for eye, src, dest, (xy, phase) in zip("LR", EYES, ("left", "right"), tables, strict=True):
            name = f"{eye}_{i:02d}.png"
            blob = read_checked(group, name, meta["images"][name])
            plane = cv2.imdecode(np.frombuffer(blob, "u1"), cv2.IMREAD_UNCHANGED)
            require(plane is not None and plane.shape == (480, 640) and plane.dtype == np.uint8,
                    "bad image in replay")
            frame[src] = plane
            frame[dest] = cv2.remap(plane, xy, phase, cv2.INTER_LINEAR,
                                    borderMode=cv2.BORDER_CONSTANT, borderValue=0)
        name = f"q6_conf_{i:02d}.bin"
        raw = read_checked(group, name, meta["native"][name])
        require(len(raw) == 640*480*3, "native length")
        frame["disp_q"] = np.frombuffer(raw, "<u2", 307200).reshape(480, 640)
        frame["conf"] = np.frombuffer(raw, "u1", 307200, 614400).reshape(480, 640)
        require(zlib.crc32(frame) == item["frame"]["crc"], "seven-byte pixel CRC mismatch")
        frame.flags.writeable = False
        yield frame


def approved_groups():
    for session_name in (archive.EARLY, archive.SESSION):
        base = archive.session(session_name)
        for branch in ("empty_ref", "dev_tune"):
            root = archive.local(base/branch)
            require(root.is_dir(), "missing development split")
            for path in sorted(root.iterdir()):
                if not path.is_dir():
                    continue
                group = archive.local(path)
                require(group.parent == root and group.resolve() == group, "recording path")
                yield group, session_name == archive.EARLY


def load_packets(prepare):
    wire, cam, maps, pair = archive.station()
    tables = remap_tables(maps)

    def load_one(task):
        group, early = task
        if early and archive.get(archive.local(group/"meta.json"))["quality"]["strict_still"] is not True:
            return None
        meta, key = archive.verify(group)
        if archive.excluded_empty(group, meta, key):
            return None
        require(meta["quality"]["strict_still"] is True and meta["native"] and
                meta["camera"] == cam and meta["expected_pair_sha256"] == pair and
                all(e["frame"]["cal"] == wire.calib_id and e["frame"]["epoch"] == wire.epoch
                    for e in meta["exposures"]), "other calibration or movement")
        frames = list(restore(group, meta, tables))
        # Retain only the packet for the terminal frame. Do not queue 216 frames.
        return key, prepare(key, frames, dict(cam))

    workers = min(6, max(1, (os.cpu_count() or 2) // 2))
    with ThreadPoolExecutor(max_workers=workers, thread_name_prefix="e97-review") as pool:
        for result in pool.map(load_one, approved_groups()):
            if result is not None:
                yield result
