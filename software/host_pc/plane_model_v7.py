"""Fit support planes in rectified disparity space. All lengths in mm."""
import cv2
import numpy as np


def rays_for(shape, fx, fy, cx, cy):
    y, x = np.indices(shape, dtype=np.float32)
    return np.stack(((x-cx)/fx, (y-cy)/fy, np.ones_like(x)), axis=-1)


def mad(x):
    return 1.4826 * np.median(np.abs(x - np.median(x)))


def refine_support_plane_irls(a, d, w, p):
    for _ in range(7):
        r = a @ p - d
        scale = np.clip(1.5*mad(r), .016, .2)
        wt = w * np.minimum(1., scale/np.maximum(abs(r), 1e-7))
        p = np.linalg.lstsq(a*wt[:, None]**.5, d*wt**.5, rcond=None)[0]
    return p


def extract_plane_candidates(rays, disp, valid, weights, fb, prior=None):
    h, w = disp.shape
    # Equal-area stratified samples. Avoid allowing a single textured patch to dominate.
    y, x = np.nonzero(valid)
    cell = y*12//h*16 + x*16//w
    rng = np.random.default_rng(9418)
    order = np.lexsort((rng.random(cell.size), cell))
    starts = np.r_[0, 1+np.flatnonzero(np.diff(cell[order]))]
    sel = order[(np.arange(len(order))-np.maximum.accumulate(
        np.where(np.isin(np.arange(len(order)), starts), np.arange(len(order)), 0))) < 32]
    y, x = y[sel], x[sel]
    a, z, wt = rays[y,x].astype(float), disp[y,x], weights[y,x]
    pool = np.ones(z.shape, bool)
    candidates = []
    for k in range(5):
        ids = np.flatnonzero(pool)
        if len(ids)<60:
            break
        ix = rng.choice(ids, (128, 3))
        ix = ix[np.abs(np.linalg.det(a[ix])) > .003]
        if not len(ix):
            break
        models = np.linalg.solve(a[ix], z[ix][...,None])[...,0]
        if prior is not None:
            models = np.vstack([prior, models])
        tol = np.clip(.007*z, .10, .35)
        cost = np.abs(a[ids] @ models.T - z[ids,None]) / tol[ids,None]
        p = models[np.argmax(np.sum(np.maximum(0, 1-cost**2),axis=0))]
        inside = pool & (np.abs(a@p-z)<tol)
        if inside.sum()<60:
            break
        p = refine_support_plane_irls(a[inside], z[inside], wt[inside], p)
        inside = pool & (np.abs(a@p-z)<tol)
        pool &= ~inside
        if inside.sum()<60:
            continue
        n = -p/max(np.linalg.norm(p),1e-8)
        # A tabletop must span the lower image and face the camera.
        if n[1] > -.08 or n[2] >= -.05:
            continue
        coverage = np.unique(cell[sel[inside]]).size
        lower = np.mean(y[inside] > .55*h)
        score = coverage*(.5+lower)*np.sqrt(inside.sum())
        if prior is not None:
            score *= np.exp(-np.median(abs(a@(p-prior)))/.20)
        candidates.append((score,p))
    if not candidates:
        raise ValueError("no_support_plane")
    return sorted(candidates, key=lambda item:-item[0])


def estimate_local_noise(residual, support, tile=64):
    h,w = support.shape
    if support.sum() < 60:
        raise ValueError("weak_support")
    base = max(.012, float(mad(residual[support])))
    scales = np.full(((h+tile-1)//tile,(w+tile-1)//tile), base, np.float32)
    for i,j in np.ndindex(scales.shape):
        sl = np.s_[tile*i:tile*(i+1),tile*j:tile*(j+1)]
        r = residual[sl][support[sl]]
        if r.size >= 24:
            scales[i,j] = np.clip(mad(r), base*.65, base*2.)
    return cv2.resize(scales,(w,h)), base


def select_support_plane(rays, disp, valid, weights, fb, prior=None):
    if valid.sum()<200:
        raise ValueError("sparse_depth")
    choices=extract_plane_candidates(rays,disp,valid,weights,fb,prior)
    p=choices[0][1]
    if prior is not None:
        # Only an independently captured empty table can constrain orientation.
        if np.dot(p,prior)<np.cos(np.deg2rad(1.))*np.linalg.norm(p)*np.linalg.norm(prior):
            raise ValueError("support_moved")
        p = np.asarray(prior)
    desk = rays @ p
    mask = valid & (desk>.25) & (np.abs(disp-desk)<np.clip(.007*desk,.10,.35))
    if mask.sum()<100:
        raise ValueError("sparse_desk")
    y,x=np.nonzero(mask)
    stride=max(1,len(y)//18000)
    ids=(y[::stride],x[::stride])
    if prior is None:
        p=refine_support_plane_irls(rays[ids].astype(float),disp[ids],weights[ids],p)
    desk=rays@p
    scale,noise=estimate_local_noise(disp-desk,mask,tile=max(12,disp.shape[1]//16))
    mag=np.linalg.norm(p)
    return dict(p=p,n=-p/mag,d=fb/mag,desk=desk,sigma=scale,noise=noise,mask=mask)


def classify_surface_points(model, disp, valid, left):
    delta = disp-model["desk"]
    height = model["d"]*delta/np.maximum(disp,.25)
    # No far wall, holes or negative background samples in the noise estimate.
    fg = valid & (model["desk"]>.25) & (height>6.) & (delta>3.5*model["sigma"])
    if abs(model["n"][2]) < .72:
        # At grazing incidence the region above the horizon can be in front
        # of the *extrapolated* support. Do not include unlit background.
        lit = left[model["mask"]]
        fg &= left > max(5.,.28*np.median(lit))
        fg &= height < .96*model["d"]
    m = cv2.morphologyEx(fg.astype(np.uint8),cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
    m = cv2.morphologyEx(m,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
    count,labels,stats,_=cv2.connectedComponentsWithStats(m)
    scores=[]
    for i,(x,y,w,h,area) in enumerate(stats[1:],1):
        if area<30 or x<=1 or y<=1 or x+w>=m.shape[1]-1 or y+h>=m.shape[0]-1:
            continue
        scores.append((area,i))
    if not scores:
        raise ValueError("no_isolated_box")
    obj=(labels==max(scores)[1]) & fg
    return np.where(valid,height,0.), obj

