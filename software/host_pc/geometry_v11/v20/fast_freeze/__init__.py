"""Optional fit and layout hooks for the sealed three-stop solver.

The caller still owns exposure admission, identity, reassociation, transfer
and plan sealing.  These functions never accept or open held LIVE frames.
"""
import numpy as np
from scipy.optimize import least_squares

from ...joint import lines
from ...panels import need
from .. import differential, still_fast, translation
from ..constrained import readout
from ..faceprint import ties
from .association import Ground
from .columns import Columns

__all__ = ["layout_factory", "fit"]


def layout_factory(visits):
    return Ground.make(visits)


def _double(a, shape):
    return type(a) is np.ndarray and a.dtype == np.float64 and a.shape == shape


def _ordinary(visits, cam, network):
    # Honor other observation types and custom discrepancy implementations.
    for value in visits:
        v = value.visit if type(value) is still_fast._Residuals else value
        if type(v) is not readout.Visit or v.cam != cam:
            return False
        for k in v.constraints:
            if type(k) is not readout.Plane:
                return False
            n = len(k.observed)
            if (not 0 < n <= 768 or not _double(k.rays, (n, 3)) or
                    not _double(k.mass, (n,)) or not _double(k.observed, (n,))):
                return False
        edge = v.contour
        if edge is not None:
            if type(edge) is not lines.Lines:
                return False
            n = len(edge.edges)
            if (not n or not _double(edge.spread, (n,)) or
                    not _double(edge.target, (2, n, 2))):
                return False
    if network is not None:
        if type(network) is not translation.Network or len(network.pairs) > 12:
            return False
        for t in network.pairs:
            if type(t) is not ties.Transfer:
                return False
            n = len(t.p)
            if not 0 < n <= 120 or not _double(t.p, (n, 3)) or not _double(t.q, (n, 3)):
                return False
    return True


def fit(layout, visits, cam, start, network=None, *, batched=False, checkpoint=None):
    """Drop-in fit hook. Keep the finite-difference solver and every exit gate."""
    if not batched or not _ordinary(visits, cam, network):
        return differential.fit(layout, visits, cam, start, network,
                                batched=batched, checkpoint=checkpoint)
    columns = Columns(layout, visits, cam, network)

    def residual(p):
        if checkpoint is not None:
            checkpoint()
        return columns.residual(p)

    def jacobian(p):
        if checkpoint is not None:
            checkpoint()
        return columns.jacobian(p)

    out = least_squares(residual, start, jac=jacobian, x_scale="jac", max_nfev=32, ftol=1.e-7)
    need(out.success and np.isfinite(out.x).all(), "non_convergent")
    mag = np.linalg.norm(out.jac, axis=0)
    need(min(mag) > 1.e-9, "missing_observable_axis")
    cond = np.linalg.cond(out.jac / mag)
    need(cond < 1.e4, "ill_conditioned")
    covariance = np.linalg.inv(out.jac.T @ out.jac)
    return out.x, dict(evaluations=out.nfev, conditional_axis_mm=np.sqrt(np.diag(covariance)[:3]),
                       condition=cond, cost=out.cost)
