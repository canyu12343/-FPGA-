"""One previously sealed, synthetic 8+3 stop. No image access on import or CLI."""
from hashlib import sha256
import os
from pathlib import Path
import sys
from types import MappingProxyType
from zlib import crc32

for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ[key] = "1"
VERIFY = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(VERIFY))
from extent_diagnosis import access
from extent_diagnosis.access import need

STILL = tuple(range(38, 46))  # physical zero-based indices
HELD = (46, 47, 48)


def _positions(selected, event):
    first = tuple(n-1 for n in selected)
    held = tuple(range(first[-1]+1, event["last"]))
    need(first == STILL and held == HELD and event["first"] == first[0]+1
         and event["issued"]+4 == event["first"] and event["seal"] == event["first"]+90,
         "wrong_8_plus_3")
    return tuple(divmod(i, access.N) for i in first+held)


def _proof():
    # These two offline helpers postdate the LIVE receipt.
    for mod, name, digest in (
        (access, "extent_diagnosis/access.py",
         "ae23d37ab30111d5da2204c515cd237483015c4f40cc37ca432d66b9c11d7756"),
        (access.audit, "movie_live/audit_playback.py",
         "ed87e623c2eed0dad0e4162cd0c9c80cca3e486639a10ffd2374e736f4df89e8"),
    ):
        path = VERIFY/name
        need(path == path.resolve() == Path(mod.__file__).resolve() and
             sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest() == digest,
             "changed_offline_reader")
    doc, selected = access.authorized()
    need(doc["hands_free"]["packed"] is False, "different_admission")
    for folder, names in (
        (VERIFY, ("movie_live/packed_replay.py", "movie_live/pipeline.py", "analytic_walk/walk.py")),
        (access.ROOT/"software/host_pc/geometry_v11/v20",
         ("trackproof/contract.py", "review_once/__init__.py", "auto_pose/timeline.py")),
    ):
        for name in names:
            path = folder/name
            need(path.resolve() == path and sha256(path.read_bytes()).hexdigest() ==
                 doc["versions"][path.relative_to(access.ROOT).as_posix()], "changed_live_contract")
    positions = _positions(selected, doc["hands_free"]["session"]["events"][0])
    b = doc["binding"]
    proofs = {}
    for slot in (3, 4):
        g, i = divmod(slot, 2)
        shard = access._json(access.MOVIE/f"receipts_{g:02d}.json", b["shards"][g])
        need(shard["kind"] == access.KIND and shard["initial"] == b["initial"]
             and shard["suite"] == b["suite"] and shard["shard"] == g
             and shard["first_index"] == 22*g and shard["frame_count"] == 22, "wrong_shard")
        proof = access._json(access.MOVIE/f"slot{slot:02d}/seal.json", shard["slots"][i])
        need(proof["index"] == slot and proof["initial"] == b["initial"] and all(
            proof[k] == shard[k][11*i:11*i+11] and len(proof[k]) == 11
            for k in ("native_crc", "live_crc")), "wrong_slot")
        proofs[slot] = proof
    for k in ("native_crc", "live_crc"):
        need(len({proofs[s][k][j] for s, j in positions}) == 11, "duplicate_exposure")
    return proofs[4]


def _tail(src, proof, wire, encode, np):
    """Read the sealed slot in strips. Only LIVE payloads 47, 48, 49 are decoded."""
    h, w = wire.HEIGHT, wire.WIDTH
    total = sha256()
    held = []
    for local in range(11):
        keep = 4*11 + local in HELD
        payload = bytearray()
        native = 0
        for y in range(0, h, 16):
            rows = min(h-y, 16)
            size = rows*w*wire.DTYPE.itemsize
            block = src.read(size)
            need(len(block) == size, "short_slot")
            total.update(block)
            if keep:
                native = crc32(block, native)
                payload.extend(encode(np.frombuffer(block, wire.DTYPE).reshape(rows, w)))
        if keep:
            need(native == proof["native_crc"][local] and
                 crc32(payload) == proof["live_crc"][local], "wrong_exposure")
            q, flags, _, _, pixels = wire.unpack(payload, False)
            need(pixels is None and not (flags & (255 ^ wire.CONF_LIVE)).any(), "non_live_fields")
            # Freeze the storage too. Neither returned plane can expose the
            # original seven-byte pixels, even by following ndarray.base.
            held.append(MappingProxyType({
                k: np.frombuffer(a.tobytes(), a.dtype).reshape(h, w)
                for k, a in (("disp_q", q), ("conf", flags))}))
    need(len(held) == 3 and not src.read(1) and
         total.hexdigest() == proof["files"]["stream.bin"], "wrong_slot_bytes")
    return tuple(held)


def load():
    """Return (eight native STILL, three independent LIVE mappings, camera, audit)."""
    proof = _proof()
    first, cam, audit = access.load()
    from compact import reference
    from geometry_v11.v20 import wire
    import numpy as np
    import cv2
    cv2.setNumThreads(1)
    marks = []
    for frame in first:
        for key in ("raw_left", "raw_right"):
            eye = np.ascontiguousarray(frame[key])
            marks.append((crc32(eye), sha256(eye).digest()))
    need(len(marks) == 16 and all(len(set(c)) == 16 for c in zip(*marks)), "duplicate_eye")
    del eye
    path = access.MOVIE/"slot04/stream.bin"
    need(path.resolve() == path and path.is_file() and path.stat().st_size == 11*access.SIZE,
         "wrong_stream")
    with path.open("rb") as src:
        held = _tail(src, proof, wire, reference.live, np)
    return first, held, cam, audit


if __name__ == "__main__":
    _proof()
    print("view132 receipt and source checks passed. No stream opened.")
