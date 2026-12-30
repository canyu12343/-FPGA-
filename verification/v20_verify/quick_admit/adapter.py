"""Use only in the roof_edges driver after the original timed module is loaded."""
from pathlib import Path
import sys

from geometry_v11.v20.quick_admit import bind

_timed = sys.modules.get("timed")
_expected = Path(__file__).resolve().parents[1] / "roof_edges" / "timed.py"
if _timed is None or Path(_timed.__file__).resolve() != _expected:
    raise ImportError("load_roof_edges_timed_first")

prepare = bind(_timed.Joined)
