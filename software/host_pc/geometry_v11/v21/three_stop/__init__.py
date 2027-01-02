"""Bounded three-placement information transfer, for research only.

Camera rotations, absolute coordinates and historical endpoints never move
across placements. Callers must supply direct bidirectional evidence and
independently check the proposed shape at the current placement.
"""
from dataclasses import dataclass
import numpy as np

from ... import measure
from ...panels import need
from ...v20 import face_information
from ...v20.registration import gram, leverage
from ...v20.triad import triangles
from ..transfer import View, Pose

OBJECTIVES = ('determinant', 'bottleneck', 'crosscheck')
ARMS = ('panel', 'slope', *OBJECTIVES)
FUNCTIONALS = np.vstack((np.eye(3), np.ones(3)))


@dataclass(frozen=True)
class Snapshot:
    """Only summary geometry and precision leave the current 8-frame burst."""
    panel: leverage.Observation
    slope: leverage.Observation

    @classmethod
    def measure(cls, box, cam, q, valid):
        view = View.build(box, cam, q, valid).panel
        slope = face_information.observations(box, cam, q, valid)['slope']
        return cls(view, slope)

    def checked(self):
        for arm in (self.panel, self.slope):
            p = np.asarray(arm.p)
            size = np.asarray(arm.spans)
            need(p.shape == (3,3) and np.isfinite(p).all()
                 and np.allclose(p, p.T, rtol=1.e-9, atol=1.e-9)
                 and np.linalg.eigvalsh(p).min() > 0., 'invalid_uncertainty')
            need(size.shape == (3,) and np.isfinite(size).all() and size.min() > 0.
                 and size[0] > 1.08*size[1], 'ambiguous_axis')
        need(np.allclose(self.panel.spans, self.slope.spans, rtol=1.e-8, atol=1.e-8),
             'changed_placement')
        return self


def exposure_risk(info):
    """Worst linearized log error variance over L, W, H and V=LWH."""
    cov = np.linalg.inv(info)
    return float(np.max(np.diag(FUNCTIONALS @ cov @ FUNCTIONALS.T)))


def loss(items):
    """All objectives operate only on observations, never on labels.

    The third criterion inflates uncertainty along disagreement directions:
    when one witness goes missing, would the estimate still be supported?
    """
    current, a, b = items
    total = current.p.copy()
    votes = [leverage.excess(current.p, t.p) for t in (a, b)]
    for v in votes:
        total += v
    # Low log-volume means high information. The volume objective is a
    # determinant of covariance, not the physical parcel volume.
    determinant = -float(np.linalg.slogdet(total)[1])
    bottleneck = exposure_risk(total)
    jackknife = []
    for v, other in zip(votes, (a,b)):
        change = np.log(other.spans / current.spans)
        jackknife.append(np.linalg.solve(current.p + v, v@change))
    disagreement = FUNCTIONALS @ (jackknife[0]-jackknife[1])
    crosscheck = bottleneck + .25*float(np.max(disagreement**2))
    return dict(determinant=determinant, bottleneck=bottleneck, crosscheck=crosscheck)


def candidates(key, graph, views):
    need(key in graph and key in views and key not in graph[key], 'missing_anchor')
    pairs = triangles(key,graph)
    need(pairs, 'missing_direct_triangle')
    linked = [key,*sorted(set().union(*pairs))]
    need(all(k in views and k not in graph[k] for k in linked), 'missing_witness')
    for i in linked:
        views[i].checked()
    options = []
    for i,j in pairs:
        items = [views[u].panel for u in (key,i,j)]
        if np.ptp(np.log([o.spans for o in items]),axis=0).max() >= np.log(1.18):
            continue
        options.append(((i,j),loss(items)))
    need(options,'inconsistent_triplets')
    chosen = {name:min(options,key=lambda x:x[1][name])[0] for name in OBJECTIVES}
    return linked,chosen


def place(items, model, cam):
    need(np.allclose(items[0].spans, model['dims'],rtol=0.,atol=1.e-6),'changed_anchor')
    dims = leverage.solve(items, 'novelty')
    m, shift = gram.support(model,dims,cam)
    return Pose.from_vertices(m['corners']), float(shift)


def paired(anchor, a, b, model, cam):
    """Three records only, for a *previously* verified triangle.

    This minimal operation intentionally cannot perform identity checking,
    evidence verification or release. Production callers need all three.
    """
    items = [v.checked().panel for v in (anchor, a, b)]
    need(len({id(v) for v in items}) == 3, 'duplicate_witness')
    need(np.ptp(np.log([v.spans for v in items]),axis=0).max()<np.log(1.18),
         'inconsistent_triplets')
    return place(items, model, cam)


def compare(key, graph, views, model, cam):
    linked,chosen = candidates(key,graph,views)
    outputs = dict.fromkeys(ARMS)
    stats = dict(linked=len(linked), distinct_choices=len(set(chosen.values())))
    for name in ARMS:
        try:
            if name in OBJECTIVES:
                a,b = chosen[name]
                pose, shift = paired(views[key],views[a],views[b],model,cam)
            else:
                pose, shift = place([getattr(views[t],name) for t in linked],model,cam)
            stats[name] = shift
            outputs[name] = pose
        except measure.NUMERIC as err:
            stats[name] = str(err)[:48]
    return outputs, stats
