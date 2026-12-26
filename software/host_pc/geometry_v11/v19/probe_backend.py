"""Session-owned surface probe accelerator. Never replace the reference class."""
from ..joint.current import Patches


class MeasuredPatches(Patches):
    _measure_python = Patches.measure

    def measure(self, q, c):
        result = self._kernels.surface(self, q, c)
        if result is None:
            self._counts["portable_patches"] += 1
            return self._measure_python(q, c)
        self._counts["fast_patches"] += 1
        return result


def install(engine, kernels, counts):
    """Share only this private anchor's prepared data, like an optical shallow copy."""
    ref = engine.patch
    if type(ref) is not Patches:
        return
    patch = MeasuredPatches.__new__(MeasuredPatches)
    vars(patch).update(vars(ref))
    patch._kernels = kernels
    patch._counts = counts
    engine.patch = patch
