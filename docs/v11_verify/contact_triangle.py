"""Contact triangle. Infer metric scale from the hardware support plane.

In gravity-aligned angular coordinates an upright parcel resting on a
measured plane has a piecewise-affine bottom. Its two slopes are tied by
orthogonality. A flat poster has just one slope. Neither the two optical
views nor the native range raster may depend on the box label.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from geometry_v11 import measure
from geometry_v11.panels import need
from geometry_v11.quality import horizon_fit as hf
from geometry_v11.joint import lines
from scipy.optimize import least_squares
import branch_geometry as start
import endpoints


def rods(c,eyes,entry,scan,k):
    """Local angular positions of three independently paired vertical transitions."""
    l,m,r=entry.edges
    az=np.array([l,m,r])
    spread=np.min(np.diff(az))
    need(spread>7. and r-l>30.,"short_rod")
    height=scan.foot[k]-scan.roof[k]
    need(height>16.,"no_height")
    front,_,_,_=hf.factors(az,scan.theta[[k]],c.F,az)
    yy=(scan.roof[k]+np.linspace(.16,.80,53)*height)[:,None]*front
    offset=np.arange(-5.,5.1,.25)
    readings=[]
    strength=[]
    vis=np.array([np.zeros(3),entry.disparity])
    for j,img in enumerate(eyes):
        coord=az-vis[j]*c.u[0]
        coord=coord/(1.-vis[j]*c.t[0]/c.F)
        xy=coord[:,None]+offset
        pix,inside=c.sample(img,xy[None,:,:].reshape(1,-1),
             np.broadcast_to(yy[:,:,None],(53,len(az),len(offset))).reshape(53,-1),0.,j)
        need(inside.all(),"outside_rod")
        lum=pix.reshape(53,len(az),-1)
        rise=lum[:,:,4:]-lum[:,:,:-4]
        polarity=np.sign(np.median(lum[:,:,-5:].mean(2)-lum[:,:,:5].mean(2),axis=0))
        h=rise*polarity[None,:,None]
        w=1.-np.square(offset[2:-2]/4.)
        curve=np.clip(h/(9.+abs(h)),0.,1.).mean(0)*np.maximum(0.,w)
        i=curve.argmax(1)
        need(min(curve.max(1))>.12,"unpaired_rod")
        window=abs(offset[2:-2]-offset[i+2,None])<2.1
        weight=np.square(np.clip(h,0.,45.))*window
        ds=(weight@offset[2:-2])/np.maximum(weight.sum(2),1.e-9)
        med=np.median(ds,axis=0)
        rel=np.clip(weight.sum(2)/170.,0.,1.)/(1.+((ds-med)/.44)**2)
        need(min(rel.sum(0))>=9.,"broken_rod")
        adj=np.average(ds,weights=rel,axis=0)
        readings.append(coord+adj)
        strength.append(curve.max(1))
    a,b=readings
    parallax=start.detector.parallax(c,a,b)
    need(min(parallax)>1. and np.max(abs(parallax/entry.disparity-1.))<.25,"moved_rod")
    return a,parallax,np.min(strength,axis=0)


def columns(edges,n):
    left,mid,right=edges
    return np.r_[hf.along(left,mid,n),hf.along(mid,right,n)]


@dataclass
class OpticalBand:
    x:np.ndarray
    channels:np.ndarray
    first:float
    stride:float

    def sample(self,curves):
        """Interpolate only image derivatives. Q6 is never interpolated."""
        n=len(self.x)
        row=((curves-self.first)/self.stride).astype("f").reshape(-1,n)
        col=np.broadcast_to(np.arange(n,dtype="f"),row.shape)
        need(max(row.shape)<32767,"large_band")
        return cv2.remap(self.channels,col,row,cv2.INTER_LINEAR).reshape((*curves.shape,2))

    def evidence(self,curves):
        grad=self.sample(curves)
        a,b=grad[...,0],grad[...,1]
        matched=np.where(a*b>0.,2.*a*np.abs(b)/(.065+abs(a)+abs(b)),0.)
        v=matched.reshape((*curves.shape[:-1],2,-1))
        vote=np.abs(v.mean(-1))*.65+np.abs(v).mean(-1)*.35
        return np.sqrt((vote[...,0]+.026)*(vote[...,1]+.026))-.026


def observations(c,eyes,x,d,y0,y1):
    stride=.3333333333333333
    y=np.arange(y0-7.,y1+7.,stride)
    need(len(y)<3500,"outside_scan")
    eye=[]
    for j,img in enumerate(eyes):
        vals,good=c.sample(img,x[None,:],y[:,None],d[None,:],j)
        # Matched derivative and a slowly varying albedo normalization.
        # Optical drift and floor texture hurt a single maximum. The final
        # score must extend along both arms in independent stereo views.
        derivative=(vals[15:-9]-vals[9:-15])*.63+(vals[18:-6]-vals[6:-18])*.37
        contrast=np.abs(vals[24:]-vals[:-24])
        sig=(derivative/(16.+.36*contrast))*(good[24:]&good[:-24])
        eye.append(np.tanh(sig*.64))
    return OpticalBand(x,np.stack(eye,axis=-1).astype("f"),float(y[12]),stride)


def discover(c,ev,edges,disparity,scan):
    x=columns(edges,42)
    pred=np.interp(x,edges,disparity)
    front,rear,dl,dr=hf.factors(edges,scan.theta,c.F,x)
    # At the horizon, support ordinate and inverse range differ by B/h.
    expected=c.h*scan.disparity/c.B
    widen=np.clip(.06*expected,8.,18.)
    test=expected[:,None]+widen[:,None]*np.linspace(-1.,1.,61)
    curves=test[:,:,None]*front[:,None,:]
    foot=observations(c,ev.eyes,x,pred,curves.min(),curves.max())
    # Weight the two measured cues by their native resolutions.
    score=foot.evidence(curves)
    base=(test-expected[:,None])/np.maximum(4.,.035*expected[:,None])
    h=np.stack([dl,np.ones_like(dl),dr],axis=1)
    mismatch=scan.disparity[:,None]*h-disparity
    step=np.mean(1./(1.+(mismatch/.37)**2),axis=1)
    match=score*np.exp(-.06*base**2)
    merit=match*(.35+scan.q[:,None])*(.70+.30*step[:,None])
    k,i=np.unravel_index(int(merit.argmax()),merit.shape)
    need(score[k,i]>.12,"unsupported_contact")
    return k,float(test[k,i]),float(score[k,i]),foot


def landmark(band,expected,split=2):
    """One unbiased local extremum on every ray, with two independent cameras."""
    limits=np.arange(-3.,3.01,.25)
    wide=band.sample(limits[:,None]+expected)
    n=len(expected)
    # A change can be reversed on two different walls. Use a separate
    # sign for each wall, shared by both optical sensors.
    polarity=np.sign(np.mean(wide[8:17].reshape(9,split,-1,2),axis=(0,2,3)))
    g=wide*np.repeat(polarity,n//split)[None,:,None]
    u=np.argmax(g[1:-1],axis=0)+1
    h=np.arange(n)[:,None]
    e=np.arange(2)
    a,b,d=(g[u+j,h,e] for j in (-1,0,1))
    step=.5*(d-a)/np.maximum(1.e-7,b*2.-a-d)
    sub=limits[u]+np.clip(step,-.5,.5)*.25
    # Centroid of the same signed lobe. Correct the quantization of a
    # half-integer plateau and downweight nearby changes in contrast.
    support=np.abs(limits[:,None,None]-sub)<1.8
    wt=(np.maximum(0.,g)**2)*support
    delta=np.sum(wt*limits[:,None,None],axis=0)/np.maximum(.001,wt.sum(0))
    ok=(b>.10)&(np.abs(sub)<2.6)&(np.abs(sub-delta)<.9)
    confidence=ok*np.minimum(1.,b/.32)
    confidence*=np.clip(1.45-abs(delta[:,0]-delta[:,1])[:,None],.05,1.)
    return expected[:,None]+delta,confidence


def bend(c,edges,bearing,angle,bottom,band):
    x=band.x
    l,m,r=edges
    def front(theta):
        return hf.factors(edges,np.array([theta]),c.F,x)[0][0]
    val,weight=landmark(band,bottom*front(angle))
    count=weight.reshape(2,-1,2).sum(1)
    need(count.min()>=7.,"ungrounded_arm")
    root=np.sqrt(weight)
    def vfit(z):
        y=z[0]*front(z[1])
        return y[:,None]+[0.,z[2]]
    def res(z):
        row=((vfit(z)-val)*root).ravel()
        return np.r_[row,z[2]*.9,(z[1]-angle)*4.,(z[0]-bottom)/3.]
    theta=np.arctan(m/c.F)
    a,b=np.deg2rad([5.,85.])-theta
    fit=least_squares(res,[bottom,angle,0.],x_scale="jac",loss="soft_l1",f_scale=.48,
           bounds=([bottom-3.,max(a,angle-.19),-.98],[bottom+3.,min(b,angle+.19),.98]),
           max_nfev=23)
    need(fit.success,"contact_motion")
    row,phi,offset=fit.x
    observed=val-np.array([0.,offset])
    curved=vfit(fit.x)-val
    # Competing model: one affine intersection between an upright sheet
    # and the ground. At a genuine fold the two lines have opposite slopes.
    a,b=np.polyfit(x,observed.mean(1),1,w=np.maximum(.001,weight.mean(1)))
    linear=np.polyval([a,b],x)[:,None]-observed
    def cost(residual):
        return np.sum(weight*np.minimum(36.,residual**2),axis=0)/np.sum(weight,axis=0)
    gain=np.sqrt(cost(linear))-np.sqrt(cost(curved))
    support=np.mean((weight>.12)&(abs(curved)<1.1),axis=1)
    points=np.mean(support.reshape(2,-1),axis=1)
    qa=hf.factors(edges,np.array([phi]),c.F,edges)[0][0]
    offset_l,_,offset_r=row*qa
    amount=row-np.interp(m,[l,r],[offset_l,offset_r])
    delta=bearing/qa
    return phi,row,offset,dict(flat_gain=gain.tolist(),arc=points.tolist(),
        apex_px=float(amount),foot_residual=np.sqrt(cost(curved)).tolist(),
        step_parallax=delta.tolist())


def height(c,eyes,edges,theta,b,d,scan,k,offset):
    # At positive elevation of the camera above the lid the rear corner
    # is visible. Its image abscissa generally differs from the front one.
    col=columns(edges,48)
    front,rear,_,_=hf.factors(edges,np.array([theta]),c.F,col)
    front,rear=front[0],rear[0]
    t0=float(scan.roof[k])
    wing=max(8.,min(24.,.25*(b-t0)))
    items=np.linspace(t0-wing,min(b-8.,t0+wing),121)
    need(items[-1]>items[0],"degenerate_height")
    inside=items[:,None]*front
    outside=items[:,None]*np.where(items[:,None]>0.,rear,front)
    lo,hi=min(inside.min(),outside.min()),max(inside.max(),outside.max())
    side=observations(c,eyes,col,d*front,lo,hi)
    back=observations(c,eyes,col,d*rear,lo,hi)
    # In the visible-slab case the two boundaries are independent steps.
    # Shorter projected lids present one unresolved silhouette.
    head=side.evidence(inside)
    edge=back.evidence(outside)
    clear=np.clip(np.mean(inside-outside,axis=1)/4.,0.,1.)
    global_signal=np.where(items>0.,(.2+edge)*(.2+head)**(.44*clear),.2+head)
    prior=(items-t0)/wing
    merit=global_signal*np.exp(-.11*prior**2)
    j=int(np.argmax(merit))
    need(0<j<len(items)-1 and max(head[j],edge[j])>.11,"invisible_cap")
    t=items[j]
    outer=t>0.
    use=back if outer else side
    profile=rear if outer else front
    y,w=landmark(use,profile*t)
    gain=y-np.array([0.,offset])
    z=gain/profile[:,None]
    for _ in range(4):
        v=w/(1.+((z-t)/.8)**2)
        need(v.sum()>12.,"weak_cap")
        t=np.sum(z*v)/np.sum(v)
    return t,dict(lid=float(head[j]),contour=float(edge[j]),visible=float(clear[j]),
           origin=t0,spread=float(np.sqrt(np.sum(v*(z-t)**2)/np.sum(v))))


def initialize(c,ev,order,report):
    _,entry,scan,k0,bound=order[0]
    edges,parallax,contrast=rods(c,ev.eyes,entry,scan,k0)
    report.update(edges=edges.tolist(),parallax=parallax.tolist(),lines=contrast.tolist())
    k,base,score,band=discover(c,ev,edges,parallax,scan)
    theta,b,offset,foot=bend(c,edges,parallax,scan.theta[k],base,band)
    support=c.B*b/c.h
    report.update(foot,theta=float(theta),b=float(b),detect=score,
        peak=float(scan.disparity[k]),support_peak=float(support),delta_y=float(offset))
    top,cover=height(c,ev.eyes,edges,theta,b,support,scan,k,offset)
    report.update(t=float(top),cap=cover)
    return np.r_[edges,b,top,theta,support]


def cuboid(c,state):
    xyz=hf.vertices(c,state)
    sizes=lines.basis(xyz)[1]
    return dict(measure.geometry(sizes[[1,2,0]],xyz,c.cam),method="facets")


def patch_depth(c,ev,state,report):
    """One robust inverse-range observation per 7x7 region of the native raster.

    Work in the true left imager grid, in the interior of each visible wall.
    Never round the model onto a resampled depth image. Avoid overwhelming a
    weak wall with all the correlated depth samples from a textured face.
    """
    l,m,r,b,t,theta,p=state
    q,valid=ev.observed
    box=hf.vertices(c,state)
    raw=lines.projection(box,c.cam)[0]
    bounds=np.maximum(0,np.floor(raw.min(0))).astype(int)
    stop=np.minimum([640.,480.],np.ceil(raw.max(0)+1.)).astype(int)
    x0,y0=bounds
    x1,y1=stop
    need(x1>x0 and y1>y0,"off_sensor")
    v,u=np.nonzero(valid[y0:y1,x0:x1])
    need(len(v)>80,"no_depth")
    u+=x0
    v+=y0
    x,y,d=c.chart(np.c_[u,v],q[v,u]/64.)
    z=hf.factors(state[:3],np.array([theta]),c.F,x)[0][0]
    keep=(x>l+3.)&(x<r-3.)&(abs(x-m)>2.5)&(y>t*z+4.)&(y<b*z-4.)&(z>.45)&(d>0.)
    need(keep.sum()>=45,"small_observation")
    v,u,x,d,z=[item[keep] for item in (v,u,x,d,z)]
    offsets=d-p*z
    peak=d/z
    patch=u//7+(v//7)*100+(x>m)*10000
    seq=np.lexsort((peak,patch))
    codes,count=np.unique(patch[seq],return_counts=True)
    med=seq[np.cumsum(count)-1-count//2]
    q6=peak[med]
    area=np.minimum(1.,count/12.)
    # A point can remain an outlier even when the floor is well supported.
    scale=.21+.0018*p
    seed=float(report["peak"])
    for _ in range(6):
        weight=area/(1.+((q6-seed)/scale)**2)
        need(weight.sum()>1.,"lost_depth")
        seed=np.sum(q6*weight)/weight.sum()
    deviations=d-seed*z
    faces=[]
    for k in (False,True):
        select=(x>m)==k
        msel=(x[med]>m)==k
        strong=select&(abs(deviations)<.35)
        need(msel.sum()>=2 and np.count_nonzero(select)>=16,"unmeasured_arm")
        faces.append(dict(count=int(select.sum()),valid=int(strong.sum()),
                 patches=int(msel.sum()),volume=float(weight[msel].sum()),
                 near=float(np.mean(deviations[select]>max(.82,.06*seed))),
                 length=float(np.ptp(x[strong])) if strong.any() else 0.,
                 median=float(np.median(abs(deviations[select])))))
    # Use uncertainties in observed disparity units. Attenuate the shared
    # floor prior when the measured support and the walls do not agree.
    sigma=.065+.007*seed
    sigma_depth=.038+.001*seed+.18/np.sqrt(weight.sum())
    tau=1./(sigma*sigma+(p-seed)**2)
    rays=np.asarray(report["step_parallax"])
    alpha=1./(.34**2+(rays-seed)**2)
    fusion=(tau*p+seed/sigma_depth**2+rays@alpha)/(tau+1./sigma_depth**2+sum(alpha))
    report.update(faces=faces,raw_peak=float(seed),fusion=float(fusion),
          contact_error=float(p-seed),median_raw=float(np.median(abs(offsets))),
          distinct=int(len(codes)),floor_mm=float(c.h))
    return float(fusion)


def prove(frames,c,ev,state,report,box):
    from geometry_v11.quality import visibility
    evidence=endpoints.check(box,report["parallax"])
    edges=endpoints.follow(ev.eyes,box,c.cam)
    report.update(safety=evidence,junction=edges)
    need(min(report["arc"])>=.52 and max(report["foot_residual"])<1.15,
         "broken_contact")
    need(report["apex_px"]>=1.2 and min(report["flat_gain"])>.09,"planar_crease")
    need(max(abs(np.asarray(report["step_parallax"])-state[6]))<1.25,"inconsistent_rods")
    for face in report["faces"]:
        need(face["valid"]>=16 and face["volume"]>1.5 and face["median"]<.35,
             "sparse_second_face")
        need(face["near"]<.085,"foreground_mask")
    need(abs(state[6]-report["raw_peak"])<.31 and
         abs(report["contact_error"])<.32+.009*state[6],"scale_conflict")
    need(min(edges["inner"][::2])>.33 and min(edges["gain"][::2])>-.25 and
         np.mean(edges["gain"])>.015,"continued_bottom")
    visibility.check(frames,c.cam,box)
    return box
