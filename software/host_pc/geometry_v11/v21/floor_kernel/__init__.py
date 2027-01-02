"""OmniStereo V21 CPU floor support-plane full-vote numerical accelerator.

Importing this package has zero side effects. Call ``prepare()`` explicitly to
verify and load the prebuilt native DLL and obtain a bound ``score`` callable
compatible with ``v19/support_cold_fast.score(r, pv, cols, errs, wt)``.
"""
from ._abi import FloorKernelError
from ._loader import prepare

__all__ = ["prepare", "FloorKernelError"]
