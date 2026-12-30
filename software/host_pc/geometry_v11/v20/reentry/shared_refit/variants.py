"""Reselect the same anchor's native sites with its fixed optical model."""
from copy import copy

import numpy as np

from ....joint import current


class Variants:
    """Short-lived builder for the one call to repeatable.prospective.

    The unmodified receiver Refit has already checked geometry and linearized
    the two-eye residuals. Only Patches, the depth rows and their loss scale
    depend on which *original* Q6 sites the policy makes eligible.
    """
    def __init__(self, initial):
        self.initial = initial
        self.attempts = 0
        self.poses = None

    def __call__(self, initial, keep):
        if initial is not self.initial:
            raise RuntimeError("shared_refit_other_anchor")
        q, original = initial.evidence.observed
        if (keep.shape != original.shape or keep.dtype != np.bool_
                or np.any(keep & ~original)):
            raise RuntimeError("shared_refit_mask_expanded")
        self.attempts += 1
        base = initial.engine
        # Always reconsider *all* faces, including formerly rejected ones.
        # The coverage denominator and full ordered probe list can change.
        patch = current.Patches(initial.chart, base.start, q, keep, base.family)
        engine = copy(base)
        engine.patch = patch
        if (np.array_equal(patch.ids, base.patch.ids)
                and np.array_equal(patch.x, base.patch.x)
                and np.array_equal(patch.y, base.patch.y)):
            # Still return a distinct Refit for paired_probes. Same faces,
            # rays, order and hull imply identical 18 observability checks.
            return engine

        # Changing the supported set can invalidate a perturbed plane. Let
        # Patches.predict perform all original checks on every perturbation.
        if self.poses is None:
            self.poses = [(base.model.vertices(dx), base.model.vertices(-dx))
                          for dx in np.eye(9)*.01]
        depth = np.stack([(patch.predict(a)-patch.predict(b))/.02 for a, b in self.poses], axis=1)
        n = base.edges.predicted.size
        engine.jac = np.vstack((base.jac[:n], depth))
        engine.soft = np.r_[base.soft[:n], np.full(len(patch.ids), base.soft[-1])]
        return engine
