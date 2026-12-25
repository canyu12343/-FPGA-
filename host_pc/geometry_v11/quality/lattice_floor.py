"""Discover planes in calibrated disparity using fixed spatial triples.

One 12x12 cell nominates one of its measured terminal rays. Deleting a
different cell cannot change its tie-breaking priority or which physical
cell ids define a proposal. A fitted plane never supplies a depth code.
The dense step and split-half tests intentionally match optics.support.
"""
from functools import lru_cache
from dataclasses import dataclass
import numpy as np
from .. import field_support as fs, panels
from ..panels import need
from ..optics import native

H,W,C=480,640,12
ROWS,COLS=H//C,(W+C-1)//C
TOTAL=ROWS*COLS


@lru_cache(maxsize=1)
def lattice():
    # Draw once from the *whole* lattice, not a compacted array of valid
    # samples. Every cell occurs in exactly 24 proposal starts.
    rng=np.random.default_rng(44013)
    triplets=rng.integers(TOTAL,size=(24*TOTAL,3),dtype=np.int32)
    triplets[:,0]=np.arange(24*TOTAL)%TOTAL
    y,x=np.divmod(triplets,COLS)
    twice=(x[:,1]-x[:,0])*(y[:,2]-y[:,0])-(x[:,2]-x[:,0])*(y[:,1]-y[:,0])
    # A common coordinate jitter of five pixels on very short baselines
    # can imply nearly arbitrary normals. Require a finite enclosed area.
    triplets=triplets[abs(twice)>24]
    triplets.flags.writeable=False
    return triplets


@dataclass(frozen=True)
class Votes:
    pixel: np.ndarray
    cell: np.ndarray
    uv: np.ndarray
    rays: np.ndarray
    d: np.ndarray
    tol: np.ndarray
    fb: float
    weight: np.ndarray

    def triples(self,available):
        mapping=np.full(TOTAL,-1,dtype=np.int32)
        mapping[self.cell[available]]=np.flatnonzero(available)
        ids=mapping[lattice()]
        ids=ids[(ids>=0).all(axis=1)]
        return ids[abs(np.linalg.det(self.rays[ids]))>.01]


def votes(ev,slot,cam):
    need(ev.med.shape==(3,H,W) and slot in (0,1,2),"vga_only")
    fb=cam["fx"]*cam["baseline_mm"]
    last=ev.items[slot]["disp_q"].astype("f")/64.-cam["d_cx"]
    v=ev.pool[slot]
    y,x=np.nonzero((v>0)&fs.measurable(last,fb))
    cell=y//C*COLS+x//C
    # Priority is an integer. The best actual observation closest to the
    # cell centre takes precedence, then smallest local raster address.
    dx,dy=x%C,y%C
    radius=(2*dx-C+1)**2+(2*dy-C+1)**2
    score=v[y,x].astype("i4")*65536-radius*144-dy*12-dx
    top=np.full(TOTAL,-1,dtype="i4")
    np.maximum.at(top,cell,score)
    keep=score==top[cell]
    idx=np.flatnonzero(keep)
    idx=idx[np.argsort(cell[idx])]
    x,y=x[idx],y[idx]
    uv=np.column_stack([x,y])
    d=last[y,x].astype(float)
    pt=.65+.6*(y>H*.55)+.2*(abs(x-cam["cx"])>.33*W)
    return Votes(y*W+x,cell[idx],uv,panels.rays(uv,cam),d,np.clip(.013*d,.12,.50),fb,pt)


def propose(samples,available,*,floor):
    ids=samples.triples(available)
    need(len(ids),"poor_sample_span")
    ray=samples.rays
    d=samples.d
    normal=np.linalg.solve(ray[ids],d[ids,None])[:,:,0]
    size=np.linalg.norm(normal,axis=1)
    valid=(size>samples.fb/4500.)&(size<samples.fb/60.)
    if floor:
        valid&=(normal[:,1]>.45*size)&(normal[:,2]>.04*size)&(abs(normal[:,0])<.45*size)
    else:
        valid&=normal[:,2]>-.35*size
    normal=normal[valid]
    need(len(normal),"no_ground_direction" if floor else "no_plane")
    w=samples.weight if floor else np.ones(len(ray))
    # Screen with a fixed subset only when dense. Re-score finalists using
    # every available cell. No image, box identity or true distance enters.
    idx=np.flatnonzero(available)
    if len(normal)>768 and len(idx)>360:
        every=available&(((samples.cell*197+43)%TOTAL)<610)
        select=np.flatnonzero(every)
        if len(select)>64:
            a=merit(samples,normal,w,select)
            order=np.argsort(-a,kind="stable")[:192]
            normal=normal[order]
    choice=merit(samples,normal,w,idx)
    plane=normal[choice.argmax()]
    rays=ray[idx]
    val=d[idx]
    for _ in range(5):
        fraction=(rays@plane-val)/samples.tol[idx]
        weight=np.sqrt(w[idx])*np.maximum(0.,1.-(fraction*.5)**2)
        plane,_,rank,_=np.linalg.lstsq(rays*weight[:,None],val*weight,rcond=None)
        need(rank==3,"floor_singular")
    return plane


def merit(s,planes,weights,ids):
    out=np.empty(len(planes))
    r=s.rays[ids].astype("f")
    z=s.d[ids,None].astype("f")
    e=s.tol[ids,None].astype("f")
    wt=weights[ids].astype("f")
    for start in range(0,len(planes),192):
        p=planes[start:start+192]
        err=(r@p.T.astype("f")-z)/e
        out[start:start+len(p)]=np.maximum(0.,1.-err*err).T@wt
    return out


def membership(samples,plane):
    prediction=samples.rays@plane
    covered=fs.measurable(prediction,samples.fb)
    good=covered&(abs(samples.d-prediction)<samples.tol)
    return covered,good


def seed(evidence,slot,cam):
    samples=votes(evidence,slot,cam)
    need(len(samples.d)>=75,"sparse_confirmed_floor")
    plane=propose(samples,np.ones(len(samples.d),bool),floor=True)
    covered,good=membership(samples,plane)
    x,y=samples.uv.T
    h,w=H,W
    need(good.sum()>=max(50,covered.sum()*.12),"weak_floor_consensus")
    u,v = x[good],y[good]
    need(np.ptp(u)>.42*w and np.ptp(v)>.19*h and (v>.55*h).sum()>=30,"no_lower_span")
    need((np.histogram(u,6,(0,w))[0]>=4).sum()>=4,"no_horizontal_span")
    n = plane/np.linalg.norm(plane)
    need(n[1]>.45 and n[2]>.04 and abs(n[0])<.45,"wall_or_ceiling")
    return plane


def dense(evidence, slot, cam):
    start = seed(evidence,slot,cam)
    h,w = evidence.med.shape[1:]
    fb = cam["fx"]*cam["baseline_mm"]
    disp = evidence.med[slot].astype("f8")/64.-cam["d_cx"]
    y,x = np.nonzero(evidence.pairs[slot]&fs.measurable(disp,fb))
    need(len(y)>=120,"too_few_floor_returns")
    z = disp[y,x]
    band = np.clip(.013*z,.12,.50)
    idx = y//12*((w+11)//12)+x//12
    region = .65+.6*(y>.55*h)+.2*(abs(x-cam["cx"])>.33*w)
    rows = np.column_stack([(x-cam["cx"])/cam["fx"],(y-cam["cy"])/cam["fy"],z,band,idx,region])
    plane = start
    for _ in range(8):
        gram, rhs = native.equations(rows,plane)
        need(np.linalg.cond(gram)<1.e5,"floor_ill_conditioned")
        result = np.linalg.solve(gram,rhs)
        delta = np.linalg.norm(result-plane)
        plane = result
        if delta<1.e-4:
            break
    norm = np.linalg.norm(plane)
    need(plane[1]>.45*norm and plane[2]>.04*norm and abs(plane[0])<.45*norm,"wall_or_ceiling")
    pred = rows[:,0]*plane[0]+rows[:,1]*plane[1]+plane[2]
    err = z-pred
    chosen = (abs(err)<band)&fs.measurable(pred,fb)
    cells = len(np.unique(idx[chosen]))
    need(cells>=50 and np.ptp(x[chosen])>.42*w and np.ptp(y[chosen])>.19*h and
         len(np.unique(idx[chosen&(y>.55*h)]))>=30,"partial_floor")
    noise = max(1./64., 1.4826*float(np.median(abs(err[chosen]-np.median(err[chosen])))))
    return plane, dict(height_mm=float(fb/norm), down_deg=float(np.rad2deg(np.arcsin(plane[2]/norm))),
                       normal=(-plane/norm).tolist(), cells=cells, sigma_px=noise)


def fit(evidence, cam, motion):
    need(0.<=motion<=1., "moved_surface")
    plane, description = dense(evidence,0,cam)
    others = [dense(evidence,i,cam)[0] for i in (1,2)]
    xy = np.array([[x,y] for x in (0.,639.) for y in (240.,479.)])
    rays = panels.rays(xy,cam)
    spread = [float(np.max(abs(rays@(p-plane)))) for p in others]
    need(max(spread)<=max(.50,3.*description["sigma_px"]),"inconsistent_floor")
    chart = native.Chart((description["normal"],description["height_mm"]),cam)
    return chart,dict(description,split_error_px=spread,motion=float(motion))
