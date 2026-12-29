"""Isolated cold_sides.boundary trial for serial E99 comparisons only.

Compile via 'with fast_boundary.trial() as candidate:' once. Enter
'with candidate():' only around the second of two same-input calls.
"""
from contextlib import contextmanager
import ctypes as ct
import os
from pathlib import Path
import subprocess
import tempfile
from unittest.mock import patch

from geometry_v11.v19 import cold_kernel, cold_sides
from geometry_v11.v20.reentry.cold_math.adapters import _scan
from geometry_v11.v20.reentry.cold_math.binding import FLAGS, HERE


@contextmanager
def trial(compiler="D:/computer/mingw64/bin/g++.exe"):
    from _ctypes import FreeLibrary
    compiler = Path(compiler)
    if not compiler.is_absolute() or not compiler.is_file():
        raise RuntimeError("local compiler missing")
    with tempfile.TemporaryDirectory(prefix="strips_", dir=Path(__file__).resolve().parent) as folder:
        output = Path(folder)/"strips.dll"
        env = dict(os.environ, TMP=folder, TEMP=folder, TMPDIR=folder)
        subprocess.run([compiler, *FLAGS, "-I", cold_kernel.SOURCE.parent,
                        HERE/"strip_rows.cpp", "-o", output], cwd=folder, env=env,
                       timeout=30, check=True, creationflags=subprocess.CREATE_NO_WINDOW)
        lib = ct.CDLL(str(output))
        try:
            scan = lib.strip_boundary
            scan.argtypes = [ct.c_void_p]*8+[ct.c_int, ct.c_int, ct.c_double, ct.POINTER(ct.c_double)]
            scan.restype = ct.c_int
            def boundary(*args, **kwargs):
                if scan is None:
                    raise RuntimeError("expired_trial")
                return _scan(scan, *args, **kwargs)
            def candidate():
                return patch.object(cold_sides, "boundary", boundary)
            # The tests also verify the original projector on the same build.
            candidate.library = lib
            yield candidate
        finally:
            scan = None
            del candidate.library
            FreeLibrary(lib._handle)
