"""Optional packed-frame motion threshold kernel. No compilation during capture."""
import ctypes as ct
from functools import lru_cache
from hashlib import sha256
import os
from pathlib import Path
import subprocess
import tempfile

import cv2
import numpy as np


HERE = Path(__file__).resolve()
SOURCE = HERE.with_suffix(".cpp")
OUTPUT = HERE.parents[4]/".sim_out/v19/auto_native"
TOOLCHAIN = Path("D:/computer/mingw64/bin/g++.exe")
MODULE = OUTPUT/("track_"+sha256(SOURCE.read_bytes()).hexdigest()[:20]+".dll")
STAMP = MODULE.with_suffix(".sha256")
SHAPE = (480, 640)
SMALL = (238, 318)


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


@lru_cache(maxsize=1)
def library():
    if os.name != "nt" or ct.sizeof(ct.c_void_p) != 8 or not MODULE.is_file():
        return None
    if (MODULE.resolve() != MODULE or STAMP.resolve() != STAMP or
            not STAMP.is_file() or digest(MODULE) != STAMP.read_text("ascii").strip()):
        raise ValueError("motion_kernel_digest")
    lib = ct.CDLL(str(MODULE))
    for entry, blocks in ((lib.pg200_anchor, 2), (lib.pg200_changes, 5)):
        entry.argtypes = [ct.c_void_p, ct.c_size_t]*blocks
        entry.restype = ct.c_int
    return lib


@lru_cache(maxsize=1)
def normalization():
    """OpenCV may use a vectorized reciprocal. Tabulate every realizable sum."""
    values = np.arange(-36*255, 36*255+1, dtype="i4")
    slots = 80*106
    result = np.empty(len(values), "f")
    for start in range(0, len(values), slots):
        selected = values[start:start+slots]
        cells = np.zeros((slots, 36), "i2")
        whole, rest = np.divmod(selected, 36)
        cells[:len(selected)] = whole[:, None]+(np.arange(36) < rest[:, None])
        image = np.zeros(SHAPE, "i2")
        image[:, :636] = cells.reshape(80, 106, 6, 6).transpose(0, 2, 1, 3).reshape(480, 636)
        filtered = cv2.boxFilter(image, cv2.CV_32F, (6, 6), normalize=True)
        result[start:start+slots] = filtered[3::6, 3:636:6].ravel()[:len(selected)]
    result.flags.writeable = False
    return result


def address(frame):
    if (not isinstance(frame, np.ndarray) or frame.shape != SHAPE or
            not frame.flags.c_contiguous or frame.itemsize != 7 or
            frame.dtype.names is None or
            any(frame.dtype.fields.get(k) != (np.dtype("u1"), i)
                for i, k in enumerate(("raw_left", "raw_right")))):
        raise ValueError("motion_packed_layout")
    return frame.ctypes.data, frame.nbytes


class Threshold:
    def __init__(self, anchor):
        self.lib = library()
        self.baseline = np.empty(SMALL, "<u4")
        self.work = np.empty((2, *SMALL), "f")
        self.masks = np.empty((2, *SHAPE), "u1")
        self.scale = normalization()
        if self.lib is None or self.lib.pg200_anchor(*address(anchor),
                self.baseline.ctypes.data, self.baseline.size):
            raise ValueError("motion_anchor")

    def samples(self, current):
        flag = self.lib.pg200_changes(*address(current),
                    self.baseline.ctypes.data, self.baseline.size,
                    self.scale.ctypes.data, self.scale.size,
                    self.work.ctypes.data, self.work.size,
                    self.masks.ctypes.data, self.masks.size)
        if flag < 0:
            raise ValueError("global_lighting_change" if flag == -2 else "motion_inputs")
        return flag, self.masks


def build():
    if os.name != "nt" or ct.sizeof(ct.c_void_p) != 8:
        raise RuntimeError("optional build requires Windows x64")
    if OUTPUT.resolve() != OUTPUT:
        raise ValueError("motion_build_redirected")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    if not MODULE.exists() and not STAMP.exists():
        with tempfile.TemporaryDirectory(dir=OUTPUT) as temp:
            out = Path(temp)/MODULE.name
            subprocess.run([TOOLCHAIN, "-std=c++17", "-O3", "-Wall", "-Wextra", "-Werror",
                            "-fno-fast-math", "-ffp-contract=off", "-static", "-shared",
                            "-Wl,--no-insert-timestamp", SOURCE, "-o", out],
                           check=True, timeout=120, creationflags=subprocess.CREATE_NO_WINDOW)
            tag = digest(out)
            out.rename(MODULE)
            with STAMP.open("x", encoding="ascii") as target:
                target.write(tag+"\n")
    library.cache_clear()
    if not library():
        raise RuntimeError("motion kernel not built")
    print("Ready", MODULE.name, digest(MODULE))


if __name__ == "__main__":
    build()
