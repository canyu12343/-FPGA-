"""A second optical measurement near a previously observed cuboid.

An empirical edge-spread fit supplies subpixel silhouette observations.
Cross-eye agreement and raw range patches are both compulsory. Emit only a
research hypothesis, never modify the seed or the exposure.
"""
from types import SimpleNamespace
import numpy as np
from scipy.optimize import least_squares
from .. import measure
from ..panels import need
from . import lines, current, edge_spread


def observe(eyes, corner, cam):
    projections = lines.projection(corner, cam)
    both = []
    for i in (0,1):
        row = {}
        for a,b,profile in edge_spread.arcs(eyes[i],projections[i]):
            valid = profile["good"]
            if valid.sum()<4:
                continue
            shifts = profile["displacement"][valid]
            loc = np.median(shifts)
            mask = valid & (abs(profile["displacement"]-loc)<.82)
            t = profile["tangent"][mask]
            if len(t)<4 or np.ptp(t)<.32 or len(t)<.23*len(mask):
                continue
            side = np.median(np.sign(profile["contrast"][mask]))
            row[a,b] = (profile["xy"][mask], loc, side)
        both.append(row)
    hits = []
    for key in sorted(both[0].keys() & both[1].keys()):
        l, r = both[0][key], both[1][key]
        if l[2]*r[2] <= 0 or abs(l[1]-r[1])>.62:
            continue
        for i,(xy,_,_) in enumerate([l,r]):
            # Equal cap per physical edge, independent of projection length.
            hits.append((i, *key, xy[np.linspace(0,len(xy)-1,min(16,len(xy)),dtype=int)]))
    need(len(hits)>=6 and len({a^b for _,a,b,_ in hits})==3, "insufficient_paired_contour")
    return hits


def solve(eyes, grid, model, cam, *, rotation=False):
    corner = np.asarray(model["corners"],float)
    m = current.Shape(corner,cam)
    face = lines.facing(corner,cam)
    patches = current.Patches(SimpleNamespace(cam=cam),corner,*grid,model["method"])
    indices = np.concatenate([v[np.linspace(0,len(v)-1,min(32,len(v)),dtype=int)] for v in patches.by_face])
    arcs = observe(eyes, corner, cam)
    members = np.arange(9) if rotation else np.array([0,1,2,6,7,8])
    xyz = np.eye(9)[members]
    z = m.d
    start = np.zeros(len(members))

    def errors(p):
        x = p@xyz
        c = m.vertices(x)
        uv = lines.projection(c,cam)
        error = []
        for i,a,b,evidence in arcs:
            v = uv[i,b]-uv[i,a]
            n = v[[1,0]]*[1,-1]/max(np.linalg.norm(v),1.e-8)
            error.append((evidence-uv[i,a])@n)
        r = (patches.predict(c)-patches.reference)[indices]
        return np.concatenate(error),r

    def objective(p):
        d, q = errors(p)
        x = p@xyz
        # Regularization scales are in projected pixels. Range residuals
        # stay in disparity; a far object cannot change its global scale
        # without paying for it in that measured quantity.
        return np.r_[d/.32, q/(.06+.001*z), x[:2]/.70, x[2]*z/.09,
                     x[3:6]/.65, x[6:]/1.2]
    bounds = np.array([2.5,2.5,.06,2.,2.,2.,4.,4.,4.])[members]
    fit = least_squares(objective,start,loss="soft_l1",bounds=(-bounds,bounds),ftol=1.e-6,max_nfev=35)
    need(fit.success and not fit.active_mask.any(),"profile_unbounded")
    after = m.vertices(fit.x@xyz)
    need(np.array_equal(lines.facing(after,cam),face),"pose_flip")
    dims = lines.basis(after)[1]
    need(np.max(abs(np.log(dims/m.length)))<np.log(1.07),"length_instability")
    ed0,q0 = errors(start)
    ed1,q1 = errors(fit.x)
    def med(data):
        return float(np.median(abs(data)))
    need(med(q1)<min(.28,med(q0)+.04) and med(ed1)<med(ed0),"no_supported_gain")
    candidate = measure.geometry(dims[[1,2,0]], after,cam)
    proof = dict(pairs=len(arcs)//2, edge=[med(ed0),med(ed1)], range=[med(q0),med(q1)])
    return dict(dims=candidate["dims"],xyz=candidate["xyz"],note=proof)
