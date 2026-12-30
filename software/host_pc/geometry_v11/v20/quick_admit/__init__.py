"""Share one ordered foreground inside an already admitted eight-STILL read."""
from copy import copy

from ... import measure
from .. import still_fast
from ..requested.regions import Ordered

__all__ = ["bind"]


class _FullScene(Ordered):
    """The full wall and roof observations use exactly the same foreground."""

    def __init__(self, scene, check):
        super().__init__(scene)
        self._check = check
        self._cloud = None

    def foreground(self):
        self._check()
        if self._cloud is None:
            points = super().foreground()
            points.flags.writeable = False
            self._cloud = points
            self._check()
        return self._cloud

    def __copy__(self):
        # Both split readers replace eyes and code on a shallow scene copy.
        # Return the original scene type without a cache or a delegating proxy.
        self._check()
        return copy(self.source)


def bind(joined):
    """Bind the existing reader class once. Do not capture a session or a burst."""
    if not callable(joined):
        raise TypeError("reader_required")

    def prepare(first, cam, note, checkpoint=None):
        """Same arguments and audit as joined(scene, first, note), no LIVE input."""
        def check():
            if checkpoint is not None:
                try:
                    checkpoint()
                except measure.NUMERIC as exc:
                    # Cancellation must escape the reader's optical fallbacks.
                    raise RuntimeError("cancelled") from exc

        def read(scene):
            return joined(_FullScene(scene, check), first, note)

        check()
        shot = still_fast._prepare(first, cam, read)
        check()
        return shot

    return prepare
