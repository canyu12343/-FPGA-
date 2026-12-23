"""Development experiment. Joint recovery of two walls from three stereo steps.

Only measured elevated inliers nominate a component. They must explain the
same inverse-depth profile as the two independently detected sets of edges.
Contours compete before safety gates. There is no hunt for a passing answer.
"""
from dataclasses import dataclass
from itertools import combinations
import numpy as np

from geometry_v11 import measure,burst
from geometry_v11.joint import facets,uprights
from geometry_v11.panels import need
from geometry_v11.quality import upright_search,edge_steps,horizon_fit as hf
from geometry_v11.optics import support,native
import target_zone
import upright_observation as detector


@dataclass
class Proposal:
    edges:np.ndarray
    disparity:np.ndarray
    prior:float
    rough:float
    certainty:float


def consensus(region):
    """Fixed-cost sample of measured points. Keep pixel coordinates and data paired."""
    i=np.arange(0,len(region.x),max(1,len(region.x)//161))
    return region.x[i],region.code[i]


def nominate(c,ev,region,limit=6):
    peaks=sorted(detector.match(c,ev.eyes,region),key=lambda z:z.x)
    if len(peaks)<3:return []
    ids=np.array(list(combinations(range(len(peaks)),3)))
    e=np.array([s.x for s in peaks])[ids]
    valid=(np.diff(e,axis=1).min(1)>6.)&(np.ptp(e,axis=1)>28.)
    if not valid.any():return []
    e,ids=e[valid],ids[valid]
    z=np.array([s.dx for s in peaks])[ids]
    v=np.array([s.strength for s in peaks])[ids]
    x,d=consensus(region)
    # Initial, broad check against a front corner. Its two slopes are
    # determined by one angle. Support is evaluated in native disparity units.
    l,m,r=[a[:,None] for a in e.T]
    offset=x-m
    grid=np.deg2rad(np.arange(8.,84.,4.))[None]-np.arctan(m/c.F)
    tan=np.tan(grid)
    sl=1./(m+c.F*tan)
    sr=-tan/(c.F-m*tan)
    dl=1.+sl*(l-m)
    dr=1.+sr*(r-m)
    valid=(np.minimum(dl,dr)>.48)&(np.maximum(dl,dr)<1.)
    zz=np.stack([dl,np.ones_like(dl),dr],axis=2)
    estimated=z[:,None,:]/np.maximum(zz,.1)
    # Median is robust to a tape stripe incorrectly paired in one eye.
    p=np.median(estimated,axis=2)
    residual=zz*p[:,:,None]-z[:,None,:]
    fit=1./(1.+(residual/(.45+.004*p[:,:,None]))**2)
    profile=fit.mean(2)*fit[:,:,1]**.5
    best=(profile*valid).argmax(1)
    row=np.arange(len(e))
    score=profile[row,best]*valid[row,best]
    front=1.+np.minimum(sl[row,best,None]*offset,sr[row,best,None]*offset)
    projected=front*p[row,best,None]
    good=1./(1.+((projected-d)/(.64+.01*d))**2)
    inside=(x>l-3.)&(x<r+3.)
    coherence=(good*inside).mean(1)
    cover=inside.mean(1)
    # Favor spatial coherence over paint contrast once all 3 steps exist.
    contrast=np.prod(v/(v+.10),axis=1)**.24
    rating=contrast*(.18+score)*(.06+coherence)*cover**2
    order=np.argsort(-rating)[:limit]
    return [Proposal(e[i],z[i],float(rating[i]),float(grid[i,best[i]]),float(score[i]))
            for i in order if rating[i]>.02]


def trace(c,ev,region,item):
    e=item.edges
    l,m,r=e
    xa,da=consensus(region)
    inside=(xa>l+1.)&(xa<r-1.)
    need(inside.sum()>=12,"unsupported_walls")
    x,d=xa[inside],da[inside]
    theta=np.deg2rad(np.arange(7.,83.,1.))-np.arctan(m/c.F)
    gain,_,dl,dr=hf.factors(e,theta,c.F,np.r_[x,e])
    allowed=(np.minimum(dl,dr)>.49)&(np.maximum(dl,dr)<1.)
    theta,gain=theta[allowed],gain[allowed]
    need(len(theta)>0,"no_orientation")
    measured=np.r_[d,item.disparity]
    peak=measured/gain
    p=np.median(peak,axis=1)
    w=np.r_[np.ones_like(x),len(x)*np.array([.06,.13,.06])]
    tau=np.r_[.29+.005*d,[.44,.36,.44]]
    for _ in range(3):
        residual=(p[:,None]*gain-measured)/tau
        weight=w/(1.+residual**2)
        p=(weight*peak).sum(1)/weight.sum(1)
    err=(p[:,None]*gain-measured)/tau
    quality=(w/(1.+err**2)).sum(1)/w.sum()
    # Use measured foreground to seed the height. No stage uses a nominal
    # box size or a distance band. The trials look for both bottom segments
    # and both visible segments of the top rim.
    yy=region.y
    dd=region.code
    guide=(region.x>l-3.)&(region.x<r+3.)&(abs(dd/np.median(p)-1.)<.38)
    need(guide.sum()>55,"inadequate_surface")
    height=np.percentile(c.h-c.B*yy[guide]/dd[guide],95.)
    need(.04*c.h<height<1.65*c.h,"unbounded_height")
    cols=np.r_[hf.along(l,m,29),hf.along(m,r,29)]
    front,rear,_,_=hf.factors(e,theta,c.F,cols)
    b=c.h*p/c.B
    t=(c.h-height)*p/c.B
    bs,foot=hf.curve_search(c,ev.eyes,cols,b,max(8.,.04*np.median(b)),front,p)
    span=min(57.,max(13.,.24*height*np.median(p)/c.B))
    ts,roof=hf.curve_search(c,ev.eyes,cols,t,span,front,p,far=rear)
    score=(bs+.04)*(ts+.045)**.77*(.02+quality)
    return hf.Sweep(e,theta,p,foot,roof,quality,bs,ts,score)


def rank(c,ev,regions):
    order=[]
    for region in regions[:2]:
        if region.score<.15*regions[0].score:continue
        try:
            nominees=nominate(c,ev,region)
        except measure.NUMERIC:continue
        for entry in nominees:
            try:
                scan=trace(c,ev,region,entry)
                k=int(scan.score.argmax())
                base=scan.pose(c,k)
                bound=facets.outlines(c,ev.eyes,base)
                weight=entry.prior**.6*scan.score[k]*bound["score"]**2
                weight*=np.sqrt(.04+bound["fold"])*np.sqrt(region.score/regions[0].score)
                order.append((float(weight),entry,scan,k,bound))
            except measure.NUMERIC:continue
    need(order,"no_supported_branch")
    return sorted(order,key=lambda t:-t[0])


def read(frames,cam):
    need(len(frames)==8,"burst_length")
    motion=burst.check([(f["raw_left"].copy(),f["raw_right"].copy()) for f in frames])
    need(motion<=1.,"moved_surface")
    ev=native.Evidence(frames)
    c,info=support.fit(ev,cam,motion)
    regions=target_zone.search(c,ev.observed,info["sigma_px"])
    return c,ev,rank(c,ev,regions)


def fit(frames,cam,report):
    c,ev,order=read(frames,cam)
    score,winner,scan,k,bound=order[0]
    report.update(merit=score,edges=scan.edges.tolist(),rows=[float(scan.foot[k]),float(scan.roof[k])],
        theta=float(np.degrees(scan.theta[k])),peak=float(scan.disparity[k]),
        depth=float(scan.q[k]),bottom=float(scan.foot_signal[k]),upper=float(scan.roof_signal[k]),
        optical=winner.disparity.tolist(),outline=bound,
        alternatives=[dict(score=t,edges=s.edges.tolist()) for t,p,s,k,b in order[1:5]])
    result,state=edge_steps.refine(c,ev,scan,k)
    report.update(state=state.tolist())
    cols=uprights.accumulate(c,*ev.observed)
    proof=upright_search.validate(frames,c,ev,cols,result)
    report.update(gain=proof["flat"]["gain_px"])
    return result
