"""Reuse the existing Win64 single-core guard before loading numerical libraries."""
import ctypes as ct
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
FLEX = HERE.parent/"flex_face"
sys.path.insert(0, str(FLEX))
import _serial as guard

ROOT, room = guard.ROOT, guard.room


def start(*, synthetic=False):
    guard.start(synthetic=synthetic)
    if synthetic:
        # The real predictors keep the earlier 220 MiB limit. Miniature
        # synthetic checks have a stricter independent cap.
        g = guard.guard
        g.LIMIT = 146*g.MiB
        limits = g._Job(flags=0x100, process_limit=g.LIMIT)
        if not g.kernel.SetInformationJobObject(g.job, 9, ct.byref(limits), ct.sizeof(limits)):
            raise ct.WinError(ct.get_last_error())
        room(synthetic=True)
