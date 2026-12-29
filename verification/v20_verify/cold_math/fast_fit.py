"""Isolated, serial A/B trial for anchor.Linearization, never for a station.

Use 'with fast_fit.trial() as candidate:' around the experiment. Enter
'with candidate():' only for a candidate solve. Compiles once outside the
timed region, stores no input, and releases the DLL at context exit.
"""
from contextlib import contextmanager
import ctypes as ct
import os
from pathlib import Path
import subprocess
import tempfile
from unittest.mock import patch

from geometry_v11.optics import anchor
from geometry_v11.v20.reentry.cold_math.adapters import Rows, _check_reduction
from geometry_v11.v20.reentry.cold_math.binding import FLAGS, HERE


@contextmanager
def trial(compiler="D:/computer/mingw64/bin/g++.exe"):
    """No import-time build. Only for a private, nonconcurrent experiment."""
    from _ctypes import FreeLibrary
    from functools import partial
    _check_reduction()
    compiler = Path(compiler)
    if not compiler.is_absolute() or not compiler.is_file():
        raise RuntimeError("local compiler missing")
    with tempfile.TemporaryDirectory(prefix="rows_", dir=Path(__file__).resolve().parent) as folder:
        output = Path(folder)/"rows.dll"
        env = dict(os.environ, TMP=folder, TEMP=folder, TMPDIR=folder)
        subprocess.run([compiler, *FLAGS, HERE/"point_rows.cpp", "-o", output],
                       env=env, cwd=folder, timeout=30, check=True,
                       creationflags=subprocess.CREATE_NO_WINDOW)
        library = ct.CDLL(str(output))
        try:
            kernel = library.point_rows
            ptr = ct.c_void_p
            kernel.argtypes = [ptr, ptr, ct.c_size_t, ptr, ct.c_size_t, ptr, ptr, ptr]
            kernel.restype = ct.c_int
            def rows(*args):
                if kernel is None:
                    raise RuntimeError("expired_trial")
                return kernel(*args)
            yield lambda: patch.object(anchor, "Linearization", partial(Rows, rows))
        finally:
            kernel = None
            FreeLibrary(library._handle)
