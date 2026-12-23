"""Independent, slow, same-pose proposal for a bounded face or a plane patch.

The FPGA proposal often covers a logo and not its carrier. Select the connected
coplanar component in the whole field. In a metric chart, estimate the common
orientation from long edges in the two cameras, discounting interior printing.
Everything returned is a search hypothesis. The live stage must re-measure
the current exposure (including the exterior, not just its interior).
"""
import cv2
import numpy as np
from .. import measure, panels as p
from ..field_lab import panel
from ..panels import need
from . import tracking


def coeff(cam, n, distance):
    a = cam["fx"] * cam["baseline_mm"] / distance * n
    b = a[:2] / [cam["fx"], cam["fy"]]
    return np.r_[b, a[2] + cam["d_cx"] - b @ [cam["cx"], cam["cy"]]]


def nominate(data, cam, seed):
    """Only measured Q6 with both cross checks may carry a patch."""
    need(seed, "no_proposal")
    pts = panel.points(data, cam, seed)
    need(abs(pts.normal[1]) < .6 and pts.normal[2] > .35, "not_vertical")
    n, offset, sigma = pts.normal, pts.distance, pts.error
    q, c = data[2:]
    step = 3
    part = np.s_[1::step, 1::step]
    raw, code = q[part], c[part]
    v,u = np.nonzero(((code & 211) == 195) & (raw >= 128) & (raw < 6144))
    X,Y = u*step+1, v*step+1
    D = raw[v,u] / 64.
    inside = ((X >= seed["x0"]) & (X <= seed["x1"]) &
              (Y >= seed["y0"]) & (Y <= seed["y1"]))
    for _ in range(2):
        a,b,k = coeff(cam,n,offset)
        mask = abs(D-(a*X+b*Y+k)) < np.clip(3.25*sigma, .29, .59)
        support = np.zeros(raw.shape,"u1")
        support[v[mask],u[mask]] = 1
        # Morphology can join nearby support, but never creates a measured point.
        blob = cv2.dilate(support, np.ones((5,5),"u1"))
        _, labels = cv2.connectedComponents(blob)
        lab = labels[v,u]
        votes = np.bincount(lab[mask & inside], minlength=1)
        need(votes.max() >= 10 and 2*votes.max() > votes.sum(), "unstable_seed")
        selected = mask & (lab == votes.argmax())
        cloud = np.column_stack([X[selected], Y[selected], D[selected]])
        need(len(cloud) >= 48, "little_measured_area")
        n,offset,sigma = p.pencil(cloud,cam)
        need(sigma < .30 and np.linalg.norm(n-pts.normal) < .17 and
             abs(n[1]) < .6 and n[2] > .35, "ambiguous_slope")
    rays = p.rays(cloud[:,:2],cam)
    slope = rays@n
    need(slope.min() > .1, "grazing_surface")
    world = rays * (offset/slope)[:,None]
    basis = p.tangent(n)
    uv = world@basis
    mid = np.median(uv,axis=0)
    center = offset*n+basis@mid
    scale = center[2]/cam["fx"]
    need(scale>0. and np.min(np.ptp(uv,axis=0))/scale >= 21., "inadequate_extent")
    return panel.Surface(n, offset, sigma, center, basis, scale, (uv-mid)/scale, cloud)


def wrap(a):
    return (a+np.pi/4.)%(np.pi/2.) - np.pi/4.


def edges(image, cam, side, patch):
    xyz = patch.center + (patch.xy*patch.scale)@patch.basis.T
    proj = p.project(xyz,cam,side)
    lo,hi = np.percentile(proj,[.3,99.7],axis=0)
    pad = np.clip((hi-lo)*.22,18.,54.)
    x,y = np.maximum(0,np.floor(lo-pad).astype(int))
    sx,sy = np.minimum(image.shape[::-1],np.ceil(hi+pad).astype(int))
    need(min(sx-x,sy-y)>=24, "little_support")
    lines = cv2.createLineSegmentDetector(cv2.LSD_REFINE_NONE).detect(image[y:sy,x:sx])[0]
    need(lines is not None,"no_edges")
    ray = p.rays(lines.reshape(-1,2)+[x,y],cam)
    ray[:,0] += side*cam["d_cx"]/cam["fx"]
    origin = np.array([side*cam["baseline_mm"],0.,0.])
    k = patch.distance - origin@patch.normal
    cos = ray@patch.normal
    need(cos.min()>.08, "grazing_view")
    chart = (ray*(k/cos)[:,None]+origin-patch.center) @ patch.basis / patch.scale
    delta = (chart[::2]-chart[1::2])
    length = np.linalg.norm(delta,axis=1)
    mid = (chart[::2]+chart[1::2])*.5
    good = length > max(8.,.12*(hi-lo).min())
    need(good.sum()>=2, "no_long_edges")
    a,b = delta[good].T
    return np.arctan2(b,a), length[good], mid[good]


def axes(data, cam, patch):
    # Vote for parallel and perpendicular lines in one metric frame. Fit
    # the strongest cluster, rather than the average of incompatible modes.
    angles = np.arange(-45.,45.,1.) * (np.pi/180.)
    both = []
    for eye, image in enumerate(data[:2]):
        phase,size,centers = edges(image,cam,eye,patch)
        q = patch.xy[::max(1,len(patch.xy)//720)]
        shape = np.column_stack((-np.sin(phase),np.cos(phase)))
        limits = np.percentile(q@shape.T,[.5,99.5],axis=0)
        side = np.sum(centers*shape,axis=1)
        near = np.min(abs(limits-side),axis=0)
        band = np.clip(.14*(limits[1]-limits[0]),9.,30.)
        weight = size**2/(1.+(near/band)**2)
        weight /= weight.sum()
        residual = wrap(angles[:,None]-phase)
        peak = (1./(1.+(residual/.045)**2))@weight
        both.append((phase, weight, peak))
    agreement = np.sqrt(both[0][2]*both[1][2])
    idx = int(np.argmax(agreement))
    initial = angles[idx]
    need(agreement[idx]>.24 and
         np.max(agreement[abs(wrap(angles-initial))>.11])<.90*agreement[idx],
         "uncertain_axes")
    observations = []
    for phase,weight,peak in both:
        angle = initial
        for _ in range(3):
            delta = wrap(phase-angle)
            w = weight/(1.+(delta/.040)**2)
            need(w.sum()>.17, "occluded_axes")
            angle += np.average(delta,weights=w)
        observations.append(angle)
    need(abs(observations[0]-observations[1])<.055,"inconsistent_orientation")
    return p.rotate(np.mean(observations))


def boundary(data,cam,seed,patch):
    rotation = axes(data,cam,patch)
    xy = patch.xy@rotation
    lo,hi = np.percentile(xy,[.5,99.5],axis=0)
    need((hi-lo).min()>=20., "tiny_surface")
    out = [panel.scan(data,cam,patch,rotation,lo,hi,a,s,18.)
           for a,s in ((0,-1),(0,1),(1,-1),(1,1))]
    offsets,angles,weights,strengths = np.array(out).T
    change = np.average(angles,weights=weights)
    need(max(abs(angles))<.1 and abs(change)<.042, "nonparallel")
    l,r,t,b = offsets
    need(min(r-l,b-t)>18., "narrow")
    dist = (xy[:,[0,0,1,1]]-offsets)*[-1.,1.,-1.,1.]
    need(np.mean(dist.max(1)>3.) <= .05,"inside_print")
    mid = np.array([(l+r)/2.,(t+b)/2.])
    flat = np.array([[l,t],[r,t],[r,b],[l,b]])
    flat = mid+(flat-mid)@p.rotate(change).T
    corners = patch.center + (flat*patch.scale)@(patch.basis@rotation).T
    uv = [p.project(corners,cam,i) for i in (0,1)]
    need(all(a.min()>=5. and (a<np.array(data[0].shape[::-1])-5.).all() for a in uv),
         "clipped_border")
    # Proposals too close to the image boundary, continued planes, and
    # an unsupported exterior all face the original independent test too.
    face = tracking.refit(data,cam,dict(left=uv[0]),seed)
    need(np.max(np.linalg.norm(uv[0]-face["left"],axis=1))<4.,"unstable_outline")
    return face


def hypothesis(data,cam,seed):
    """Return immutable numeric proposals only. Never return live measurements."""
    reasons = {}
    result = dict(reasons=reasons)
    if not seed:
        reasons["patch"] = "no_proposal"
        return result
    try:
        chart = nominate(data,cam,seed)
        result["site"] = dict(normal=chart.normal.tolist(),distance=float(chart.distance),
            bounds=np.percentile(chart.samples[:,:2],[2.,98.],axis=0).tolist())
    except measure.NUMERIC as exc:
        reasons["patch"] = str(exc)[:56]
    else:
        try:
            face = boundary(data,cam,seed,chart)
            result.update(plane=face,method="chart")
            return result
        except measure.NUMERIC as exc:
            reasons["border"] = str(exc)[:56]
    standard,reason = tracking.fit(data,cam,seed)
    if standard is not None:
        result.update(plane=standard,method="standard")
    else:
        reasons["standard"] = reason
    return result
