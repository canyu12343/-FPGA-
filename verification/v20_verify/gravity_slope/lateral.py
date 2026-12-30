"""Test framing changes under the two-endpoint noise model. Standard library only."""
from itertools import combinations
import json
import math

from leverage import information, plan


def direction(corners):
    a, b = corners[:2]
    if abs(b[1]-a[1]) < 1.e-6:
        raise ValueError('not upright')
    return (b[0]-a[0])/(b[1]-a[1]), (b[2]-a[2])/(b[1]-a[1])


def shift(corners, dx):
    r, _ = direction(corners)
    return [[a+dx,b-r*dx,c] for a,b,c in corners]


def rays(cam, corners, eye):
    return [((x-eye*cam['baseline_mm'])/z, y/z) for x,y,z in corners]


def pixels(cam, corners, eye):
    return [(cam['fx']*x+cam['cx']-eye*cam['d_cx'], cam['fy']*y+cam['cy'])
            for x,y in rays(cam,corners,eye)]


def interval(cam, corners):
    """All parallel-to-floor displacements keeping eight corners in both eyes."""
    r,_ = direction(corners)
    lo,hi = -math.inf, math.inf
    for eye in (0,1):
        for (x,y),(_,_,z) in zip(pixels(cam,corners,eye),corners,strict=True):
            q = cam['fx']*cam['baseline_mm']/z + cam['d_cx']
            if z<=60 or not 1. < q < 94.:
                raise ValueError('outside_depth')
            for at,gain,width in ((x,cam['fx']/z,cam['width']),(y,-cam['fy']*r/z,cam['height'])):
                if gain == 0.:
                    if not (8. <= at < width-8.):
                        raise ValueError('outside_frame')
                    continue
                a,b = (8.-at)/gain,(width-8.-at)/gain
                lo,hi = max(lo,min(a,b)), min(hi,max(a,b))
    if not lo < hi:
        raise ValueError('empty_interval')
    return lo,hi


def verticals(cam, corners):
    """Visible upright endpoints. Require both adjacent walls and 22px aperture."""
    take = set()
    for bit in (2,4):
        a = corners[0]
        v = [b-c for b,c in zip(corners[bit],a)]
        dot = lambda x,y: sum(p*q for p,q in zip(x,y,strict=True))
        side = [eye*cam['baseline_mm']*v[0]-dot(a,v) for eye in (0,1)]
        if max(side)<0.:
            at = 0
        elif min(side)>dot(v,v):
            at = bit
        else:
            return ()
        step = 6-bit
        face = (at,at+1,at+1+step,at+step)
        for eye in (0,1):
            xy = pixels(cam,corners,eye)
            for i,idx in enumerate(face):
                u = xy[idx]
                b,c = xy[face[i-1]],xy[face[(i+1)%4]]
                det = (b[0]-u[0])*(c[1]-u[1]) - (b[1]-u[1])*(c[0]-u[0])
                if abs(det)<22.*max(math.dist(u,b),math.dist(u,c),1.e-8):
                    return ()
        take.update([at,at+step])
    return tuple(sorted(take))


def info_for(cam, pts, ids, eye):
    _,z = direction(pts)
    uv = rays(cam,pts,eye)
    gain = (cam['fx']/.25)**2
    return sum(gain*(uv[j][0]*uv[j+1][1]-uv[j][1]*uv[j+1][0])**2/
               max(1.e-25,(1-z*uv[j][1])**2+(1-z*uv[j+1][1])**2) for j in ids)

def upper(cam, pts, eye):
    # Determinant is affine in the translation, so the max magnitude of the
    # numerator is at an endpoint. Bound the denominator independently.
    uv0,uv1 = [rays(cam,shift(pts,d),eye) for d in interval(cam,pts)]
    _,z = direction(pts)
    power = 0.
    for j in range(0,8,2):
        def det(row):
            return row[j][0]*row[j+1][1]-row[j][1]*row[j+1][0]
        num = max(det(uv0)**2,det(uv1)**2)
        aa = [1.-z*uv0[i][1] for i in (j,j+1)]
        bb = [z*(uv0[i][1]-uv1[i][1]) for i in (j,j+1)]
        r = max(0.,min(1.,-sum(a*b for a,b in zip(aa,bb))/max(1.e-30,sum(b*b for b in bb))))
        den = sum((a+b*r)**2 for a,b in zip(aa,bb))
        if den < 1.e-20:
            raise ValueError('singular_ray')
        power += (cam['fx']/.25)**2 * num/den
    return power


def assess(cam, boxes):
    poses = [b['corners'] for b in boxes]
    spans = [interval(cam,p) for p in poses]
    lo,hi = max(a for a,b in spans), min(b for a,b in spans)
    b = information(cam,boxes[0],0)[0]

    def worst(values):
        # Check each eye and every omitted pose, as in solve.solve().
        return max(b/math.sqrt(sum(sub)) for info in values for sub in combinations(info,2))

    bound = worst([[upper(cam,p,j) for p in poses] for j in range(2)])
    # An optimistic bound for placements on a 1 mm grid. Permit different
    # shifts for all stops and eyes; even a physically impossible winner is
    # included. This test cannot accept or prescribe a real-world gesture.
    separate, traces = [[],[]], []
    for p,(start,end) in zip(poses,spans,strict=True):
        best = [0.,0.]
        trace = {}
        for dx in range(math.floor(start)+1,math.ceil(end)):
            translated = shift(p,dx)
            seen = verticals(cam,translated)
            if seen:
                trace[dx] = tuple(info_for(cam,translated,seen,eye) for eye in (0,1))
                for eye in (0,1):
                    best[eye] = max(best[eye],trace[dx][eye])
        traces.append(trace)
        for eye in (0,1):
            separate[eye].append(best[eye])
    independent = worst(separate) if all(min(i)>0. for i in separate) else None
    def relaxed(width):
        # Bounded variation in *extra* shift between the three stops.
        # No eye ever receives less than its actual information.
        trials = []
        offsets = sorted(set().union(*traces))
        for d in offsets:
            groups = [[f[x] for x in range(d,d+width+1) if x in f] for f in traces]
            if all(groups):
                votes = [[max(row[i] for row in g) for g in groups] for i in (0,1)]
                trials.append((worst(votes),d))
        return trials

    trials = relaxed(0)
    drift = {str(d): min(relaxed(d), default=(None,None))[0] for d in (20,50,100)}
    minimum = min(trials, default=(None,None))
    if ((minimum[0] is not None and (independent is None or minimum[0] < independent-1.e-9))
            or (independent is not None and independent < bound-1.e-9)):
        raise AssertionError('lateral bound violated')
    return dict(synthetic=True, diagnostic_only=True, hand_motion_approved=False,
                interval_mm=(lo,hi), ideal_free_shift_lower_px=bound, feasible=len(trials),
                extra_travel_mm_lower_px=drift,
                visible_independent_lower_px=independent,
                best_common_mm=minimum[1], best_common_px=minimum[0],
                common_under_budget=sum(err<=.10 for err,dx in trials))


if __name__ == '__main__':
    print(json.dumps(assess(*plan()),allow_nan=False))
