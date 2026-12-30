"""The real compact encoder, independent project7 DLL and OSH4 receiver ABI."""
import ctypes as ct
from hashlib import sha256
from pathlib import Path
import sys
from zlib import crc32

from limits import HERE, MIB, check, need

check()
ROOT = HERE.parents[2]
HOST = ROOT / "software/host_pc"
V20 = HOST / "geometry_v11/v20"
sys.path[:0] = [str(HOST), str(HERE.parent)]
import numpy as np
from geometry_v11.v20 import wire, wire_native as native
from compact import reference

PROJECT = V20 / "slot_project/project.cpp"
BLOCK = wire.LIVE * wire.PAYLOAD
SHAPE = wire.HEIGHT, wire.WIDTH
LAYOUT = np.dtype([("raw_left", "u1"), ("raw_right", "u1"), ("left", "u1"),
                   ("right", "u1"), ("disp_q", "<u2"), ("conf", "u1")])
need(SHAPE == (720, 1280) and BLOCK == 2304000 and wire.DTYPE == LAYOUT
     and wire.CONF_LIVE == 0x92 and wire.COUNT == 921600, "layout")
need(Path(wire.__file__).resolve() == V20 / "wire.py"
     and Path(native.__file__).resolve() == V20 / "wire_native.py"
     and Path(reference.__file__).resolve() == HERE.parent / "compact/reference.py"
     and reference.w is wire, "wrong_codec_source")


def sha(data):
    return sha256(data).digest()


def checked(path):
    tag = path.with_suffix(".sha256")
    need(path.resolve() == path and tag.resolve() == tag and path.is_file() and tag.is_file()
         and 0 < path.stat().st_size <= 8 * MIB and tag.stat().st_size <= 128,
         "missing_or_invalid_registered_library")
    stamp = native.digest(path)
    need(tag.read_text("ascii").strip() == stamp, "changed_registered_library")
    return stamp


def versions():
    # Bind exactly the registered project7 binary without importing trackproof
    # (which would load SciPy, OpenCV and unrelated geometry solvers).
    project = native.TARGET / ("project7_" + native.digest(PROJECT)[:20] + ".dll")
    receiver = native.names()[0]
    files = [Path(reference.__file__), Path(wire.__file__), Path(native.__file__),
             HOST / "udp_contest_v9.py", native.SRC, PROJECT, HERE / "live_codec.py",
             HERE / "limits.py", HERE / "spool.py", HERE / "compare.py"]
    sources = {p.relative_to(ROOT).as_posix(): native.digest(p) for p in files}
    return project, dict(project7=checked(project), osh4=checked(receiver), sources=sources)


def planes():
    return tuple(np.empty(SHAPE, k) for k in ("<u2", "u1", "?", "u1"))


def freeze(fields):
    for field in fields:
        field.flags.writeable = False
    return fields


def equal(a, b):
    need(len(a) == len(b) == 4, "missing_plane")
    for x, y in zip(a, b, strict=True):
        need(x.shape == y.shape == SHAPE and x.dtype == y.dtype
             and not x.flags.writeable and not y.flags.writeable and np.array_equal(x, y),
             "plane_mismatch")


class Codec:
    def __init__(self):
        project, self.binding = versions()
        self.dll = ct.CDLL(str(project))
        self.project = self.dll.project7
        p, u = ct.c_void_p, ct.c_uint32
        self.project.argtypes = [ct.c_char_p, u, p, p, p, p, u, p, u]
        self.project.restype = ct.c_int
        self.restore = native.connect().osh4_restore

    def decode(self, payload, invalid, excluded):
        need(type(payload) is bytes and len(payload) == BLOCK, "live_length")
        fields = planes()
        status = self.restore(ct.c_char_p(payload), BLOCK, *(x.ctypes.data for x in fields),
                              wire.COUNT, invalid, excluded)
        need(status == 0, "bad_live_or_count")
        return freeze(fields)

    def audit(self, raw, native_sha, native_crc):
        need(type(raw) is bytes and len(raw) == wire.COUNT * LAYOUT.itemsize
             and sha(raw) == native_sha and crc32(raw) == native_crc, "bad_native")
        pixels = np.frombuffer(raw, wire.DTYPE).reshape(SHAPE)
        payload = reference.live(pixels)
        need(len(payload) == BLOCK, "bad_projection_length")
        reduced = bytearray(BLOCK)
        need(native.connect().osh4_reduce(pixels.ctypes.data, pixels.nbytes,
                                          native.address(reduced), BLOCK) == 0
             and reduced == payload, "native_live_disagreement")
        del reduced
        expected = planes()
        counts = (ct.c_uint32 * 2)()
        status = self.project(raw, len(raw), *(x.ctypes.data for x in expected),
                              wire.COUNT, counts, len(counts))
        need(status == 0, "project7_refused")
        freeze(expected)
        equal(expected, self.decode(payload, *counts))
        equal(expected, wire.unpack(payload, False)[:4])
        return payload, tuple(counts)
