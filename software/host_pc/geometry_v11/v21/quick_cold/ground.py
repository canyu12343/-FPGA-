"""Stationary VGA only. Keep the original fitter and all three votes independent.

The bulk proposals are only used for float32 ordering. The final iterative
fit starts from a fresh double precision solve of the winning ray triple.
Neither half may initialize the other. No calibration or frame is cached.
"""
import numpy as np

from ... import field_support, panels
from ...optics import native, support
from ...panels import need
from ...v19 import support_cold_fast as original


def draw(evidence, slot, cam):
    x,y,d,rng = original.sample(evidence,slot,cam)
    rays = panels.rays(np.column_stack([x,y]),cam)
    ids = rng.integers(len(d),size=(5200,3))
    return x,y,d,rays,ids


def choose(norm, rays, d, tol, point, score):
    r, obs = rays.astype('f'),d[:,None].astype('f')
    errors, wt = tol[:,None].astype('f'),point.astype('f')
    best, top = -1., None
    for start in range(0,len(norm),192):
        result = score(r,norm[start:start+192],obs,errors,wt)
        loc = int(result.argmax())
        if result[loc] > best:
            best,top = result[loc],start+loc
    need(top is not None and np.isfinite(best),'no_ground_direction')
    return top


def initial(ev, slot, cam, score):
    from ..plane_triples import candidates
    x,y,d,rays,ids = draw(ev,slot,cam)
    fb = cam['fx']*cam['baseline_mm']
    idx,norm = candidates(rays,d,ids,fb)
    if not len(idx):
        # Preserve the distinct original failure reasons on degenerate scenes.
        return support.seed(ev,slot,cam,numeric=original)
    point = .65+.6*(y>480*.55)+.2*(abs(x-cam['cx'])>.33*640)
    tol = np.clip(.013*d,.12,.50)
    winner = choose(norm,rays,d,tol,point,score)
    trio = ids[idx[winner]]
    plane = np.linalg.solve(rays[trio],d[trio,None])[:,0]
    if not np.array_equal(plane.astype('f'),norm[winner].astype('f')):
        return support.seed(ev,slot,cam,numeric=original)
    for _ in range(5):
        fraction = (rays@plane-d)/tol
        weight = np.sqrt(point)*np.maximum(0.,1.-(fraction*.5)**2)
        plane,_,rank,_ = np.linalg.lstsq(rays*weight[:,None],d*weight,rcond=None)
        need(rank==3,'floor_singular')
    pred = rays@plane
    covered = field_support.measurable(pred,fb)
    good = covered & (abs(d-pred)<tol)
    need(good.sum()>=max(50,covered.sum()*.12),'weak_floor_consensus')
    u,v = x[good],y[good]
    need(np.ptp(u)>.42*640 and np.ptp(v)>.19*480 and (v>.55*480).sum()>=30,
         'no_lower_span')
    need((np.histogram(u,6,(0,640))[0]>=4).sum()>=4,'no_horizontal_span')
    n = plane/np.linalg.norm(plane)
    need(n[1]>.45 and n[2]>.04 and abs(n[0])<.45,'wall_or_ceiling')
    return plane


def fit_slot(ev, slot, cam, score):
    """Keep every native return and every spatial gate from optics.support.dense."""
    need(ev.med.shape==(3,480,640) and slot in (0,1,2),'wrong_grid')
    plane = initial(ev,slot,cam,score)
    fb = cam['fx']*cam['baseline_mm']
    disp = ev.med[slot].astype('f8')/64.-cam['d_cx']
    y,x = np.nonzero(ev.pairs[slot] & field_support.measurable(disp,fb))
    need(len(y)>=120,'too_few_floor_returns')
    z = disp[y,x]
    band = np.clip(.013*z,.12,.50)
    idx = y//12*54+x//12
    region = .65+.6*(y>.55*480)+.2*(abs(x-cam['cx'])>.33*640)
    rows = np.column_stack([(x-cam['cx'])/cam['fx'],(y-cam['cy'])/cam['fy'],z,band,idx,region])
    for _ in range(8):
        gram,rhs = native.equations(rows,plane)
        need(np.linalg.cond(gram)<1.e5,'floor_ill_conditioned')
        result = np.linalg.solve(gram,rhs)
        delta = np.linalg.norm(result-plane)
        plane = result
        if delta<1.e-4:
            break
    norm = np.linalg.norm(plane)
    need(plane[1]>.45*norm and plane[2]>.04*norm and abs(plane[0])<.45*norm,'wall_or_ceiling')
    pred = rows[:,0]*plane[0]+rows[:,1]*plane[1]+plane[2]
    err = z-pred
    chosen = (abs(err)<band)&field_support.measurable(pred,fb)
    votes = np.bincount(idx[chosen])
    cells = int(np.count_nonzero(votes))
    need(cells>=50 and np.ptp(x[chosen])>.42*640 and np.ptp(y[chosen])>.19*480 and
         np.count_nonzero(np.bincount(idx[chosen & (y>.55*480)]))>=30,'partial_floor')
    # Half-window residuals never set the full-window scale.
    if slot:
        return plane, None
    errors = err[chosen]
    noise = max(1./64.,1.4826*float(np.median(abs(errors-np.median(errors)))))
    return plane,dict(height_mm=float(fb/norm),down_deg=float(np.rad2deg(np.arcsin(plane[2]/norm))),
                      normal=(-plane/norm).tolist(),cells=cells,sigma_px=noise)


def agree(plane, info, others, cam, motion):
    need(0.<=motion<=1.,'moved_surface')
    need(len(others)==2,'both_halves_required')
    xy = np.array([[x,y] for x in (0.,639.) for y in (240.,479.)])
    rays = panels.rays(xy,cam)
    spread = [float(np.max(abs(rays@(p-plane)))) for p in others]
    need(np.isfinite(spread).all() and max(spread)<=max(.5,3.*info['sigma_px']),
         'inconsistent_floor')
    return dict(info,split_error_px=spread,motion=float(motion))
