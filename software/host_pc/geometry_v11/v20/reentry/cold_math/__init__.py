"""Optional x64 accelerators for the private 640x480 cold nomination only."""
from functools import lru_cache, partial
import ctypes as ct
import os

from .binding import artifacts, digest


@lru_cache(maxsize=1)
def load():
    """Never compile or install a hook in a capture process."""
    if os.name != "nt" or ct.sizeof(ct.c_void_p) != 8:
        return None
    path, stamp = artifacts()
    if not path.exists() and not stamp.exists():
        return None
    if not (path.is_file() and stamp.is_file() and
            stamp.read_text("ascii").strip() == digest(path)):
        raise RuntimeError("nomination_kernel_digest")
    from .adapters import _check_reduction
    _check_reduction()
    ptr = ct.c_void_p
    lib = ct.CDLL(str(path))
    lib.point_rows.argtypes = [ptr, ptr, ct.c_size_t, ptr, ct.c_size_t, ptr, ptr, ptr]
    lib.point_rows.restype = ct.c_int
    lib.strip_boundary.argtypes = [ptr]*8 + [ct.c_int, ct.c_int, ct.c_double, ct.POINTER(ct.c_double)]
    lib.strip_boundary.restype = ct.c_int
    lib.tile_votes.argtypes = [ptr, ct.c_size_t]*4 + [ct.POINTER(ct.c_int)]
    lib.tile_votes.restype = ct.c_int
    return lib


def attach(chart, kernels):
    """Never attach to a shared ground chart or to an active tracker's fit."""
    from ....v19.cold_seed import Nomination
    if type(chart) is not Nomination:
        return False
    from .adapters import Rows, _scan
    chart.nomination_linearizer = partial(Rows, kernels.point_rows)
    chart.nomination_strip = partial(_scan, kernels.strip_boundary)
    return True
