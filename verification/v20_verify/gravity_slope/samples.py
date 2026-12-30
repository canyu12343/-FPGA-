"""Sparse optical readings from the fixed three-stop, eight-exposure plan.

No output dimensions or labels enter selection. Projected box edges delimit
a search only. An edge contributes the measured image offsets or nothing.
"""
from dataclasses import replace

import numpy as np

from geometry_v11.joint import lines
from geometry_v11.panels import need
from geometry_v11.v20.floor_anchor import cross, geometry, optic, support


def local_minima(loss, texture):
    """Symmetric two-eye translation. Reject competing troughs before fitting."""
    need(loss.ndim == 2 and loss.shape == (len(texture), len(optic.GRID))
         and np.isfinite(loss).all(), 'invalid_photo_cost')
    rows = np.arange(len(loss))
    k = np.argmin(loss, axis=1)
    good = texture & (k > 0) & (k < len(optic.GRID)-1)
    kk = np.clip(k, 1, len(optic.GRID)-2)
    left, mid, right = [loss[rows, kk+i] for i in (-1,0,1)]
    curve = left + right - 2*mid
    sub = (left-right)*.5 / np.maximum(1.e-9,curve)
    delta = optic.GRID[kk] + optic.STEP*sub
    good &= (curve > 1.e-9) & (np.abs(sub) <= .5 + 1.e-8) & (abs(delta) <= .75)
    edge = np.pad(loss, ((0,0),(1,1)), constant_values=np.inf)
    other = ((loss <= edge[:,:-2]) & (loss <= edge[:,2:])
             & (abs(optic.GRID[None,:]-delta[:,None]) >= 2*optic.STEP))
    second = np.min(np.where(other, loss, np.inf),axis=1)
    good &= second > mid + 1.e-6
    return delta, good


def seams(eyes, model, cam):
    """One record per physical upright and eye. No duplicated positions."""
    data = lines.extract(eyes, np.asarray(model['corners']), cam, radius=3.)
    groups = []
    for a,b in np.unique(data.edges, axis=0):
        if int(a ^ b) != 1:         # bit 0 is height in lines.basis()
            continue
        take = (data.edges == [a,b]).all(1)
        for eye in range(2):
            px = data.target[eye,take]
            sd = data.spread[take]
            need(len(px) == len(sd) and np.isfinite(px).all()
                 and np.isfinite(sd).all() and np.min(sd) > 0., 'bad_line')
            groups.append((eye, int(min(a,b)), px, sd))
    need(len(groups) >= 2, 'missing_vertical_edge')
    return groups


def measure(visits, supports, plan, check):
    """Common locations chosen exclusively using first halves and prior Q6."""
    layout, cam, state, boxes = geometry.recover(visits, plan.unpack())
    up, h = layout.layout.vertical, float(state[3])
    med = np.stack([entry.bind(v) for entry,v in zip(supports,visits,strict=True)])
    nominal = support.prediction(cam,up,h)
    ids = cross.locations(visits,boxes,cam,nominal,med[:,0])
    base = optic.Patch.build(cam,up,h,ids)
    # A shared scale shift would force the sought intercept to zero.
    # Measure a local additive shift on a sheared 7x7 plane instead.
    patch = replace(base, unit=np.ones_like(base.q))
    x, y = support.X[ids], support.Y[ids]
    records = []
    for part in range(2):
        stops = []
        for i,visit in enumerate(visits):
            check()
            eyes = visit.train if part == 0 else visit.check
            evidence = seams(eyes,boxes[i],cam)
            native = support.supported(med[i,part,ids], nominal[ids])
            need(native.mean() >= .75, 'lost_Q6_coverage')
            loss, texture = patch.scan(eyes)
            delta, unique = local_minima(loss,texture)
            take = native & unique
            support.broad(ids[take],cam)
            # Patch.pair places half the correction on each eye. Use the
            # observed left coordinate, not the nominal centre or midpoint.
            uvq = np.column_stack((x+.5*delta,y,nominal[ids,0]+delta))[take]
            counts = dict(available=len(ids), supported=int(native.sum()),
                          textured=int(texture.sum()), distinct=len(uvq),
                          upright=len(evidence)//2)
            stops.append((uvq,evidence,counts))
        records.append(stops)
    return cam, up, h, records
