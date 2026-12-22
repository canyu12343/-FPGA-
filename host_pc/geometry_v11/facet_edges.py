"""No empty image required: intersect a measured upright panel with a measured table.

Search signed edge profiles in both rectified eyes on calibrated rays. The
opposite rim is probed *on the top*, not projected onto the front. No pixels
are copied from earlier exposures and no physical size is supplied.
"""
import numpy as np
import cv2
from silhouette_seed_v10 import support,check_planes
from udp_contest_v9 import reliable
from . import panels as geom,measure,fixed_session,relief
from .panels import need,unit
MODES=("peak","ridge")


def table_fit(data,cam):
    q,c=data[2:]
    check_planes(data[:2],q,c)
    (vertical,height,_,cal),sd,count=support(q,c,cam)
    fb=cam["fx"]*cam["baseline_mm"]
    init=-vertical*(fb/height)
    # The proposal need not be exact. Refit d(u,v) only on measured inliers.
    step=max(2,int(np.sqrt(q.size/30000)))
    y,x=np.nonzero(reliable(q[::step,::step],c[::step,::step]))
    y*=step; x*=step
    ray=geom.rays(np.column_stack((x,y)),cam)
    d=q[y,x]/64.-cam["d_cx"]
    v=init
    for _ in range(6):
        diff=d-ray@v
        good=(abs(diff)<max(8/64.,5.*sd))&(d>0)
        a=ray[good]
        need(len(a)>=100 and np.ptp(a[:,0])>.2 and np.ptp(a[:,1])>.12,"sparse_support")
        wt=(1.+(diff[good]/max(4/64.,1.7*sd))**2)**-2
        v=np.linalg.solve((a.T*wt)@a,(a.T*wt)@d[good])
    n=-unit(v)
    b=fb/np.linalg.norm(v)
    need(n@vertical>.995 and abs(b-height)<.08*height and n[1]<-.35,"unstable_support")
    return (n,b,geom.tangent(n),cal),sd


def frame(data,cam,table):
    n,b,_,_=table
    h,w=data[0].shape
    candidates=[]
    for f in geom.patches(data,cam)[0]:
        raw=f["xyz"]
        xy=f["base"][:,:2]
        if abs(f["n"]@n)>.18:continue
        z=raw@n+b
        scale=f["scale"]
        if np.percentile(z,50)<5.*scale or np.percentile(z,10)>np.percentile(z,90)*.45:continue
        center=np.median(xy,axis=0)/[w,h]
        if max(abs(center-.5))>.34:continue
        score=len(xy)/(1.+12*np.sum((center-.5)**2))
        candidates.append((score,f))
    need(candidates,"no_upright_face")
    candidates.sort(key=lambda pair:-pair[0])
    f=candidates[0][1]
    normal=unit(f["n"]-n*(n@f["n"]))
    right=unit(np.cross(normal,n))
    R=np.stack([right,n,normal]).T
    xyz=f["xyz"]
    offset=np.median(xyz@normal)
    O=normal*offset-n*b+right*np.median(xyz@right)
    xyz=(xyz-O)@R
    x0,x1=np.percentile(xyz[:,0],[5,95])
    top=np.percentile(xyz[:,1],96)
    s=f["scale"]
    need(min(x1-x0,top)>16*s and (O[2]>0),"unresolved_front")
    return O,R,s,np.array([x0,x1,top])


def scan(data,cam,A,B,v,span,step):
    need(step>0 and 6*step<span[1]-span[0]<step*1500,"empty_search")
    length=np.arange(span[0]-2*step,span[1]+2*step,step)
    score,t,energy=geom.rim(data[:2],cam,A,B,v,length,samples=67)
    # Local peaks only. Refine a peak by a centroid of the derivative
    # response on independent samples of the same physical border.
    ix=np.nonzero((score[1:-1]>=score[:-2])&(score[1:-1]>score[2:])&(score[1:-1]>=.24))[0]+1
    need(ix.size,"unconfirmed_edge")
    peaks=[]
    for j in ix[np.argsort(-score[ix])[:8]]:
        ok=energy[:,j]>4.
        if ok.mean()<.32:continue
        where=slice(max(0,j-2),min(len(t),j+3))
        wt=np.minimum(energy[ok,where],64.)**2
        centers=wt@t[where]/np.maximum(wt.sum(1),.01)
        loc=float(np.median(centers))
        peaks.append((loc,float(score[j]),float(ok.mean())))
    need(peaks,"weak_edges")
    return peaks


def ridge(values,mode,s,data,cam,A,B,v):
    """For a paired, opposite-signed shadow/highlight use the line of symmetry.

    Two same-signed edges do not define a symmetric ridge. Only combine if
    the reversal is seen over the line length and in both eyes.
    """
    center,score,fraction=values[0]
    if mode=="ridge":
        for other,second,cov in values[1:]:
            width=abs(other-center)
            if second<.60*score or min(cov,fraction)<.50 or not 1.5*s<width<=8*s:continue
            dl=min(.75*s,.28*width)
            x=np.array([center-dl,center+dl,other-dl,other+dl])
            samples=A+np.linspace(.1,.9,47)[:,None,None]*(B-A)+x[:,None]*v
            for i,im in enumerate(data[:2]):
                z,valid=geom.at(im,geom.project(samples,cam,i))
                if np.mean(((z[:,1]-z[:,0])*(z[:,3]-z[:,2])<-12.)&valid.all(1))<.5:break
            else:return (center+other)/2,width/2
    return center,0.


def proposal(data,cam,base,mode,*,rear_selector=None):
    need(mode in MODES,"fit_mode")
    O,R,s,(left,right,top)=base
    u,n,w=R.T
    def search(a,b,k,limits,step=.55):
        return scan(data,cam,O+R@a,O+R@b,R[:,k],limits,s*step)
    radius=min((right-left)*.35,max(18*s,.15*(right-left)))
    edges=[search([0,0,0],[0,top,0],0,(x-radius,x+radius)) for x in (left,right)]
    x0,x1=(e[0][0] for e in edges)
    need(x1-x0>.7*(right-left),"interior_stripe")
    foot=search([x0,0,0],[x1,0,0],1,(-10*s,10*s))
    crest=search([x0,0,0],[x1,0,0],1,(top-.23*top,top+max(.24*top,20*s)))
    a,b=O+x0*u,O+x1*u
    y0,band0=ridge(foot,mode,s,data,cam,a,b,n)
    y1,band1=ridge(crest,mode,s,data,cam,a,b,n)
    h=y1-y0
    need(h>=16*s and abs(y0)<min(9*s,.15*h),"unsupported_contact")
    front0,front1=a+y1*n,b+y1*n
    mid=(front0+front1)*.5
    need(mid[2]>0 and mid@n<0,"top_invisible")
    slope=np.linalg.norm(geom.project(mid+w*s,cam)-geom.project(mid,cam))
    need(slope>.10,"unobservable_rear")
    step=.55*s/slope
    back=scan(data,cam,front0,front1,w,(12*step,2*max(h,x1-x0)),step)
    if rear_selector is None:
        need(len(back)<2 or back[1][1]<.88*back[0][1],"ambiguous_rear")
        need(back[0][2]>.45,"unconfirmed_edges")
    else:
        # The independent burst test can only choose a measured binocular peak.
        index=rear_selector(back,front0,front1,w,n)
        need(type(index) is int and 0<=index<len(back),"bad_rear_index")
        back=[back[index]]
    depth=back[0][0]
    need(min(e[0][2] for e in edges+[crest,foot])>.40,"unconfirmed_edges")
    lengths=np.array([h,x1-x0,depth])
    axes=np.stack([n,u,w])*lengths[:,None]
    first=O+x0*u+y0*n
    corners=first+np.column_stack([(np.arange(8)&i)>0 for i in (1,2,4)])@axes
    box=measure.geometry(lengths[[1,2,0]],corners,cam,sensor=data[0].shape[::-1])
    return box,dict(foot_offset=float(y0),bands_mm=[float(band0),float(band1)],
                    rear_pixels=float(slope*depth/s),scales=[float(s),float(s/slope)],
                    edge_support=[f[0][2] for f in edges+[foot,crest,back]])

def lid(box,data,cam):
    """Test independent top measurements and separation beyond the rear rim."""
    q,c=data[2:]
    pts=np.asarray(box["corners"])
    origin=pts[1]
    u,v=pts[[3,5]]-origin
    normal=unit(np.cross(u,v))
    K=cam["fx"]*cam["baseline_mm"]
    uv=np.asarray(box["left"])[[1,3,7,5]]
    mask=np.zeros(q.shape,"u1")
    cv2.fillConvexPoly(mask,np.rint(uv).astype("i"),1)
    core=cv2.erode(mask,np.ones((7,7),"u1"),borderValue=0)
    y,x=np.nonzero(core)
    trusted=reliable(q[y,x],c[y,x])
    x,y=x[trusted],y[trusted]
    need(len(x)>=20,"sparse_lid")
    rays=geom.rays(np.column_stack((x,y)),cam)
    expected=K*(rays@normal)/(normal@origin)
    need(expected.min()>0,"top_invisible")
    delta=abs(q[y,x]/64.-cam["d_cx"]-expected)
    xyz=rays*(K/expected[:,None])
    frac=(xyz-origin)@u/(u@u)
    along=(xyz-origin)@v/(v@v)
    ok=delta<1.
    bins=np.clip((frac*4).astype(int),0,3)+4*(along>.5)
    blocks=np.bincount(bins[ok],minlength=8)
    # Sample beyond the back in the same image, rather than checking a
    # fictitious depth extrapolated along an infinite lid.
    edge=origin+v+np.linspace(.08,.92,53)[:,None]*u
    pix=geom.project(edge,cam)
    ray=geom.project(edge+v*.1,cam)-pix
    ray/=np.maximum(np.linalg.norm(ray,axis=1,keepdims=True),1.e-8)
    ix,iy=np.rint(pix[:,None]+ray[:,None]*np.array([10.,15.,20.])[:,None]).astype(int).transpose(2,0,1)
    inside=(ix>=0)&(iy>=0)&(ix<q.shape[1])&(iy<q.shape[0])
    ix=np.clip(ix,0,q.shape[1]-1);iy=np.clip(iy,0,q.shape[0]-1)
    okout=inside&reliable(q[iy,ix],c[iy,ix])
    drop=K/edge[:,2,None]+cam["d_cx"]-q[iy,ix]/64.
    farther=((drop>1.)&okout).any(1)
    return dict(known=int(len(ok)),agree=int(ok.sum()),cells=int((blocks>=3).sum()),
                rear_cells=int((blocks[4:]>=3).sum()),farther=float(farther.mean()),
                median_px=float(np.median(delta)))


def assess(box,data,cam,table,sd):
    proof=fixed_session.depth_proof(box,data,cam)
    rise=relief.certify(box,data,table,sd)
    top=lid(box,data,cam)
    need(top["agree"]>=max(20,.20*top["known"]) and top["cells"]>=4 and
         top["rear_cells"]>=2 and top["farther"]>.30,"unverified_rear")
    return dict(depth_proof=proof,relief=rise,lid=top)


def prepare(data,cam):
    table,sd=table_fit(data,cam)
    return table,sd,frame(data,cam,table)


def solve(data,cam,mode="ridge",*,job=None):
    table,sd,base=job if job is not None else prepare(data,cam)
    box,checks=proposal(data,cam,base,mode)
    return dict(method="facets_"+mode,box=box,checks=checks,inherited_dimensions=False,
                accuracy_verified=False,**assess(box,data,cam,table,sd))
