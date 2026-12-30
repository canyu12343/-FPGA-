"""Optional E99 rim-only arithmetic. No compiler or camera access on import."""
import ctypes as ct
import os

from . import binding


def identity():
    """The parent checks the artifact without loading it into the station."""
    path, digest = binding.checked()
    return path.name, digest


def load():
    """Called once in the supplementary helper before its startup handshake."""
    if os.name != "nt" or ct.sizeof(ct.c_void_p) != 8:
        raise RuntimeError("rim_native_requires_win64")
    from ....optics import native
    from ....v19 import cold_kernel
    from .. import cold_math
    from . import scans, angles

    if not native.connect() or cold_kernel.library() is None or cold_math.load() is None:
        raise RuntimeError("rim_native_prerequisite_missing")
    path, digest = binding.checked()
    lib = ct.CDLL(str(path))
    p, i, d = ct.c_void_p, ct.c_int, ct.c_double
    lib.rim_transitions.argtypes = [p]*6+[d, i, i, p]
    lib.rim_grid.argtypes = [p]*6
    lib.rim_energy.argtypes = [p]*3
    for kernel in (lib.rim_transitions, lib.rim_grid, lib.rim_energy):
        kernel.restype = i
    if identity() != (path.name, digest):
        raise RuntimeError("changed_rim_native_build")
    return _Worker(lib, (path.name, digest))


class _Worker:
    def __init__(self, lib, signature):
        self.lib = lib
        self.identity = signature

    def nominate(self, chart, q, valid, eyes, kernels, check):
        from ....v19 import cold_seed, track_seed
        from . import scans, angles
        import numpy as np
        if (type(chart) is not cold_seed.Nomination or len(eyes) != 2
                or not all(type(a) is np.ndarray and a.shape == (480, 640)
                           and a.dtype == dtype and a.flags.c_contiguous and a.flags.aligned
                           for a, dtype in zip((q, valid, *eyes), (np.uint16, np.bool_, np.uint8, np.uint8)))
                or kernels is None):
            raise RuntimeError("rim_native_provider_mismatch")
        columns = scans.accumulate(chart, q, valid)
        optical = scans.Scans(self.lib, chart, eyes)
        search = angles.Search(chart, optical, kernels.strip_boundary)
        rows = _candidates(chart, columns, search, check)
        # Full adjustment, flat-wall challenge, downstream competition and
        # witnesses stay in the original routines. Only nominations are local.
        return track_seed.fit_rows(chart, q, valid, eyes, columns, rows, check)


def _candidates(chart, columns, search, check):
    from .... import measure
    from ....v19 import cold_groups
    for mode in cold_groups.modes(columns):
        check("rim_mode")
        x0, x1 = mode.span
        try:
            peaks = search.scans.peaks(chart, columns, mode)
            if not any(x <= x0+11. for x, _ in peaks) or not any(x >= x1-11. for x, _ in peaks):
                continue
            triples = cold_groups.triples(chart, columns, mode, peaks)
        except measure.NUMERIC:
            continue
        accepted = 0
        for merit, profile, height in triples:
            if profile.left <= x0+11. and profile.right >= x1-11.:
                best = search.best(columns, mode, merit, profile, height, check)
                if best is not None:
                    yield best
                    accepted += 1
                    if accepted == 3:
                        break
