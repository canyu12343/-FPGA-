"""Fixed, signed view132 diagnostic inputs. No renderer, label or replay entry."""
from hashlib import sha256
from pathlib import Path
import sys
from zlib import crc32

HERE = Path(__file__).resolve().parent
VERIFY = HERE.parent
ROOT = VERIFY.parents[1]
sys.path[:0] = [str(VERIFY / "movie_live"), str(VERIFY), str(ROOT / "software/host_pc")]
import audit_playback as audit
from audit_playback import need

need(Path(audit.__file__).resolve() == VERIFY/"movie_live/audit_playback.py", "wrong_audit")
SEAL = "c85e84b74c70261ba94ce99033ec8fccf33ae5fba81e5a647b3823cc857c6a85"
MOVIE = ROOT/".sim_out/v20/optical_warp/movie_a"
KIND = "movie_hd_osh4_11_v1"
N = 11
HD = (720, 1280)
SIZE = 7 * HD[0] * HD[1]


def request(doc):
    """Bind the actual command, lock and irrevocable delivery to one failed visit."""
    binding = doc["binding"]
    need(binding["suite"] == "movie_a" and binding["frame_count"] == 132
         and not binding["full_movie"] and binding["ready"] is None
         and len(set(binding["shards"])) == len(binding["shards"]) == 6, "wrong_prefix")
    hands = doc["hands_free"]
    need(hands["fast_still"] is True and hands["rebin"] is False
         and doc["decoder"] == audit.PIPELINE, "different_preparation")
    events = hands["session"]["events"]
    need(len(events) == len(doc["audit"]) == len(doc["delivered"]) == 1, "one_visit_only")
    e, result = events[0], doc["audit"][0]
    need((e["generation"], e["issued"], e["first"], e["last"], e["seal"])
         == (1, 35, 39, 49, 129) and e["stationary"] is True
         and e["incomplete"] is False and e["retired"] is None
         and doc["delivered"][0] == dict(generation=1, issued=35, first=39,
                                          last_live=49, released=129)
         and result["visit"] == 1 and result["first"] == e["first"]
         and result["eligible"] is False and result["reason"] == "no_supported_transition"
         and result["solver_ms"] is None, "different_visit")
    return tuple(range(e["first"], e["first"] + 8))


def authorized():
    doc = audit.read("view132", SEAL)
    audit.analyze(doc)
    selected = request(doc)
    # Bind the relevant projection, data layouts and stage selection. Unrelated
    # revisions to the VGA controller cannot change this 720p endpoint probe.
    code = ("udp_contest_v9.py", "geometry_v11/burst.py", "geometry_v11/panels.py",
            "geometry_v11/measure.py")
    v20 = ("requested/__init__.py", "requested/book.py", "still_fast/__init__.py",
           "extent/__init__.py", "perimeter/scene.py", "upright/unfold.py",
           "wire.py", "hd_probe.py", "constrained/readout.py")
    files = [ROOT/"software/host_pc"/name for name in code]
    files.extend(ROOT/"software/host_pc/geometry_v11/v20"/name for name in v20)
    files.extend(VERIFY/name for name in ("movie/movie_reader.py", "movie_live/bridge.py",
                                         "compact/reference.py"))
    for f in files:
        need(f.resolve() == f and f.is_file() and
             sha256(f.read_bytes()).hexdigest() == doc["versions"][f.relative_to(ROOT).as_posix()],
             "changed_source_" + f.name)
    return doc, selected


def _json(path, seal):
    need(path.resolve() == path and path.is_file() and path.stat().st_size < 262144,
         "indirect_or_missing_manifest")
    with path.open("rb") as src:
        return audit.parse(src.read(262144), seal)


def _take(src, size, selected, sha, native, live, live_crc):
    """Hash a whole public slot, materializing only requested immutable bytes."""
    h = sha256()
    out = []
    for j in range(N):
        if j in selected:
            data = src.read(size)
            need(len(data) == size and crc32(data) == native[j] and live_crc(data) == live[j],
                 "wrong_exposure")
            h.update(data)
            out.append(data)
        else:
            remaining = size
            while remaining:
                block = src.read(min(remaining, 262144))
                need(block, "short_slot")
                h.update(block)
                remaining -= len(block)
    need(not src.read(1) and h.hexdigest() == sha, "slot_byte_mismatch")
    return out


def load():
    doc, selected = authorized()
    from compact import reference
    from geometry_v11.v20 import wire
    import numpy as np
    import cv2

    need(Path(reference.__file__).resolve() == VERIFY/"compact/reference.py"
         and Path(wire.__file__).resolve() == ROOT/"software/host_pc/geometry_v11/v20/wire.py",
         "wrong_import")
    # start.json is the sealed public instrument header used by movie_reader.
    # Only the optical instrument is needed. No recipe, schedule or private input.
    b = doc["binding"]
    public = _json(MOVIE/"start.json", b["initial"])
    inst = public["instrument"]
    need(public["suite"] == b["suite"] and inst["kind"] == KIND and inst["synthetic"] is True
         and all(inst[key] is False for key in ("physical", "blind", "rtl_continuous"))
         and inst["grid_sha"] == b["grid_sha"] and inst["native"] == [N, *HD, 2]
         and inst["layout"] == [list(pair) for pair in wire.DTYPE.descr]
         and inst["numpy"] == np.__version__ and inst["opencv"] == cv2.__version__,
         "wrong_instrument")

    def image(data):
        return np.frombuffer(data, wire.DTYPE).reshape(HD)

    first, last = (selected[0]-1)//N, (selected[-1]-1)//N
    frames = []
    for slot in range(first, last+1):
        group, pos = divmod(slot, 2)
        shard = _json(MOVIE/f"receipts_{group:02d}.json", b["shards"][group])
        need(shard["kind"] == KIND and shard["initial"] == b["initial"]
             and shard["suite"] == b["suite"] and shard["shard"] == group
             and shard["frame_count"] == 2*N and shard["first_index"] == group*2*N,
             "wrong_shard")
        folder = MOVIE/f"slot{slot:02d}"
        proof = _json(folder/"seal.json", shard["slots"][pos])
        need(proof["initial"] == b["initial"] and proof["index"] == slot and
             all(proof[k] == shard[k][pos*N:(pos+1)*N] and len(proof[k]) == N
                 for k in ("native_crc", "live_crc")), "wrong_slot")
        path = folder/"stream.bin"
        need(path.resolve() == path and path.is_file() and path.stat().st_size == N*SIZE,
             "wrong_stream")
        local = [j for j in range(N) if slot*N+j+1 in selected]
        with path.open("rb") as src:
            blocks = _take(src, SIZE, local, proof["files"]["stream.bin"], proof["native_crc"],
                           proof["live_crc"], lambda data: crc32(reference.live(image(data))))
        frames.extend(image(block) for block in blocks)
    need(len(frames) == len(selected) == 8, "missing_still")
    return tuple(frames), inst["cam"], doc["audit"][0]
