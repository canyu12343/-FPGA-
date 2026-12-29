"""Synthetic-only adapter for comparing one measured-floor search.

Create a fresh Search for one call of track_seed.pairs. No global patch or
cache. Keep the existing recipes for mode votes, the 19-angle fit, ranking,
both optical passes, verification and conflict handling.
"""
from collections import Counter
from types import FunctionType

import numpy as np

from geometry_v11.v19 import cold_groups, cold_sides
from geometry_v11.v20.reentry import fast_rim


def _bind(fn, **providers):
    """Test-only dependency injection into a private copy of a Python function.

    A production implementation would pass the providers explicitly.
    No source rewriting and no change to any imported function's globals.
    """
    local = FunctionType(fn.__code__, {**fn.__globals__, **providers},
                         fn.__name__, fn.__defaults__, fn.__closure__)
    local.__kwdefaults__ = fn.__kwdefaults__
    return local


def _key(a):
    return a.dtype.str, a.shape, a.tobytes()


def _angles(xm, focal):
    b = xm[:, None, None]
    phi = np.linspace(.13, 1.44, 19)[None, :, None] - np.arctan(b / focal)
    tan = np.tan(phi)
    # cold_groups uses the first tangent for each bit-identical centre.
    _, roots, group = np.unique(xm.view(np.uint64), return_index=True, return_inverse=True)
    return phi, tan[roots[group.reshape(-1)]]


class Search:
    accumulate = staticmethod(cold_sides.Grouped.accumulate)

    def __init__(self):
        self.work = Counter()
        self._last = self._modes = None
        self._tables = {}
        self._direct = {}

    def modes(self, columns, limit=4):
        if (not cold_groups._standard(columns) or type(limit) is not int
                or limit != 4 or not 8 <= len(columns.x) <= 1600):
            return cold_groups.modes(columns, limit)
        stamp = tuple(_key(x) for x in (columns.x, columns.disparity, columns.votes,
                                         columns.height))
        if self._last != stamp:
            self._modes = cold_groups.modes(columns, limit)
            self._last = stamp
            self.work["vote_passes"] += 1
        else:
            self.work["vote_reuse"] += 1
        return self._modes

    def _fit_groups(self, chart, x, d, priority, xl, xm, xr):
        """Skip only zero-score triples or an identical ordered fit.

        For fixed middle, left supports are nested as the left edge moves.
        Right supports are nested independently. Exact sorted cut positions
        therefore identify identical masks even for unsorted, repeated x.
        Sorting is for keys only. The fit still receives every original x.
        """
        count = len(xm)
        self.work["requested"] += count
        def direct():
            self.work["computed"] += count
            return cold_groups._fit_groups(chart, x, d, priority, xl, xm, xr)

        if (count < 8 or type(chart.F) not in (float, np.float64, int)
                or not 1. < chart.F < 1.e6 or not 6 <= len(x) <= 384
                or any(a.dtype != np.float64 or not np.isfinite(a).all()
                       or np.max(np.abs(a)) > 1.e6
                       for a in (x, d, priority, xl, xm, xr))
                or priority.min() < 0. or priority.max() > 1.):
            return direct()
        sx = np.sort(x)
        lo = np.searchsorted(sx, xl+2., side="right")
        mid = np.searchsorted(sx, xm, side="right")
        hi = np.searchsorted(sx, xr-2., side="left")
        eligible = np.flatnonzero((mid-lo >= 2) & (hi-mid >= 2))
        if not len(eligible):
            self.work["zero_score"] += count
            z = np.zeros((count, 19))
            return z, z, z, z[:, :, None]

        # Memoization is restricted to the same exact ordered numeric lanes.
        # Brightness, geometric cover and the three actual peak coordinates
        # are consumed outside this adapter at their ORIGINAL row positions.
        stamp = (float(chart.F), _key(x), _key(d), _key(priority))
        table = self._tables.get(stamp)
        bits = xm.view(np.uint64)
        previous = self._direct.get(stamp)
        if table is None and previous is not None and np.intersect1d(previous[0], bits).size:
            # Materialize the first direct pass only if a second pass actually
            # shares its centres. Direct passes have no duplicate support keys.
            prev_bits, low, high, (a, b, peak, angles) = previous
            entries = {k: i for i, k in enumerate(zip(prev_bits, low, high), 1)}
            _, roots, ix = np.unique(prev_bits, return_index=True, return_inverse=True)
            tangent = np.tan(angles)[roots[ix.reshape(-1)], :, 0]
            data = np.stack((a, b, peak, tangent))
            table = entries, np.concatenate((np.zeros((4, 1, 19)), data), axis=1)
        if table is None and len(eligible) == count:
            # Fast exit for dense evidence and different endpoints. The radix
            # is strictly greater than any cut index, including the last one.
            radix = len(x)+1
            ix = np.unique(bits, return_inverse=True)[1].reshape(-1)
            if np.unique((ix*radix+lo)*radix+hi).size == count:
                self.work["direct_fans"] += 1
                result = direct()
                self._direct[stamp] = bits.copy(), lo, hi, result
                return result
        entries = {} if table is None else table[0].copy()
        prior = len(entries)
        mapping = np.zeros(count, dtype=np.intp)
        pick = []
        for k in eligible:
            key = bits[k], lo[k], hi[k]
            pos = entries.get(key)
            if pos is None:
                pos = len(entries)+1
                entries[key] = pos
                pick.append(k)
            mapping[k] = pos

        # Check that changing the leading batch dimension cannot change the
        # input ray fan through a vector/scalar transcendental rounding path.
        phi, tan = _angles(xm, chart.F)
        if pick:
            take = np.asarray(pick)
            reduced_phi, reduced_tan = _angles(xm[take], chart.F)
            if (not np.array_equal(reduced_tan.view(np.uint64), tan[take].view(np.uint64))
                    or not np.array_equal(reduced_phi.view(np.uint64), phi[take].view(np.uint64))):
                return direct()
            a, b, peak, _ = cold_groups._fit_groups(chart, x, d, priority,
                                                     xl[take], xm[take], xr[take])
            if not all(np.isfinite(v).all() for v in (a, b, peak)):
                return direct()
            block = np.stack((a, b, peak, reduced_tan[:, :, 0]), axis=0)
            previous = np.zeros((4, 1, 19)) if table is None else table[1]
            data = np.concatenate((previous, block), axis=1)
        else:
            data = table[1]
        if not np.array_equal(data[3, mapping[eligible]].view(np.uint64),
                              tan[eligible, :, 0].view(np.uint64)):
            return direct()
        self._tables[stamp] = entries, data
        self._direct.pop(stamp, None)
        self.work["zero_score"] += count-len(eligible)
        self.work["computed"] += len(pick)
        self.work["shared"] += len(eligible)-len(pick)
        self.work["cross_pass"] += int((mapping[eligible] <= prior).sum())
        return data[0, mapping], data[1, mapping], data[2, mapping], phi

    def triples(self, chart, cols, mode, peaks, limit=16):
        # Retain the full score matrix, including the positions of zero rows.
        # This also preserves the production quicksort tie ordering.
        fn = _bind(cold_groups.triples, _fit_groups=self._fit_groups)
        return fn(chart, cols, mode, peaks, limit)

    def hypotheses(self, chart, eyes, columns, limit=10):
        fn = _bind(cold_sides.hypotheses, cold_groups=self)
        return fn(chart, eyes, columns, limit, grouped=True)

    def extra(self, chart, eyes, columns, **kwargs):
        fn = _bind(fast_rim.candidates, cold_groups=self)
        return fn(chart, eyes, columns, **kwargs)
