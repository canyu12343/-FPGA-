"""Experimental nomination only. Cannot approve a measurement or change hardware."""
from .columns import Support, Columns
from .prism import Prism


def propose(cam, n, h, sigma, q, valid):
    chart = Support.make(cam, n, h, sigma)
    return Prism.fit(Columns.read(chart, q, valid))
