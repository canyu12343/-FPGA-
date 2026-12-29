"""Private single-thread A/B of the VGA ground sampler. No import-time build."""
from contextlib import contextmanager
import ctypes as ct
from functools import partial
import os
from pathlib import Path
import subprocess
import tempfile

from geometry_v11.v20.reentry import ground
from geometry_v11.v20.reentry.cold_math import tiles
from geometry_v11.v20.reentry.cold_math.binding import COMPILER, FLAGS

HERE = Path(__file__).resolve().parent
OUTPUT = HERE.parents[2]/".sim_out/v20/ground_speed"


@contextmanager
def _library(source):
    from _ctypes import FreeLibrary
    if (os.name != "nt" or ct.sizeof(ct.c_void_p) != 8 or not COMPILER.is_file()
            or source.resolve() != source or OUTPUT.resolve() != OUTPUT):
        raise RuntimeError("local_build_unavailable")
    OUTPUT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="votes_", dir=OUTPUT) as folder:
        dll = Path(folder)/"votes.dll"
        subprocess.run([COMPILER, *FLAGS, source, "-o", dll], cwd=folder,
                       env=dict(os.environ, TMP=folder, TEMP=folder, TMPDIR=folder),
                       timeout=30, check=True, creationflags=subprocess.CREATE_NO_WINDOW)
        if dll.stat().st_size > 5*1024**2 or dll.resolve() != dll:
            raise RuntimeError("unexpected_build_output")
        library = ct.CDLL(str(dll))
        try:
            yield library
        finally:
            FreeLibrary(library._handle)


@contextmanager
def trial():
    """Use the production sampler with a private, short-lived test build."""
    with _library(Path(tiles.__file__).with_name("tile_votes.cpp")) as library:
        kernel = library.tile_votes
        kernel.argtypes = [ct.c_void_p, ct.c_size_t]*4 + [ct.POINTER(ct.c_int)]
        kernel.restype = ct.c_int
        provider = tiles.Sampler(kernel, {})
        provider.fit = partial(ground.fit, numeric=provider)
        try:
            yield provider
        finally:
            provider.kernel = None
