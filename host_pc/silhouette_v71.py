"""Perspective silhouette of a cuboid viewed from a shallow angle."""
from itertools import product
import numpy as np
import cv2
from scipy.optimize import least_squares

VERTICES=np.array(list(product((-.5,.5),(-.5,.5),(0.,1.))))


def rot(theta):
    co,si=np.cos(theta),np.sin(theta)
    return np.array([[co,-si],[si,co]])


def seed_from_surfaces(rays,disp,hmap,mask,fb,basis,noise):
    h=hmap[mask]
    if len(h)<100: raise ValueError("sparse_surfaces")
    # Fit the top mode, not a fixed percentile of all three visible surfaces.
    plo,phi=np.percentile(h,[74,99.5])
    radius=np.clip(2*noise,.65,3.)
    upper=h[(h>=plo)&(h<=phi+radius)]
    axis=np.linspace(plo,phi,81)
    sample=upper[::max(1,len(upper)//1800)]
    density=np.exp(-.5*((axis[:,None]-sample)/radius)**2).sum(axis=1)
    level=axis[density.argmax()]
    H=np.median(upper[np.abs(upper-level)<radius])
    if not np.isfinite(H) or H<=0: raise ValueError("ambiguous_top_mode")
    useful=mask&(hmap>.13*H)&(hmap<H+2*radius)
    xy=(rays[useful]*(fb/disp[useful,None]))@basis
    if len(xy)<64: raise ValueError("sparse_projection")
    center=np.median(xy,axis=0)
    p=xy[::max(1,len(xy)//2400)]-center
    angles=np.deg2rad(np.arange(0.,90.,.5))
    t=np.stack((np.cos(angles),np.sin(angles)))
    u=p@t
    v=p@np.stack((-t[1],t[0]))
    widths=[np.diff(np.percentile(c,[1,99],axis=0),axis=0)[0] for c in (u,v)]
    theta=angles[np.argmin(widths[0]*widths[1])]
    # Vertical faces provide yaw estimates independent of the top silhouette.
    side=xy[(hmap[useful]>.20*H)&(hmap[useful]<.78*H)]
    if len(side)>80:
        local=theta+np.deg2rad(np.arange(-6.,6.1,.25))
        def score(t):
            coords=side@rot(t)
            return sum(np.histogram(c,bins=max(8,min(200,int(np.ptp(c)/1.5))))[0].max()
                       for c in coords.T)
        theta=max(local,key=score)
    lo,hi=np.percentile(xy@rot(theta),[1,99],axis=0)
    dims=(hi-lo)/.98
    if min(dims)<5 or max(dims)>1500: raise ValueError("bad_surface_extent")
    return np.r_[((lo+hi)*.5)@rot(theta).T,theta,dims,H],side


def project(q,n,b,basis,cam,eye):
    fx,fy,cx,cy,B,dcx=cam
    p=(VERTICES[:,:2]*q[3:5])@rot(q[2]).T+q[:2]
    xyz=p@basis.T+(VERTICES[:,2:]*q[5]-b)*n
    xyz[:,0]-=eye*B
    if np.min(xyz[:,2])<10: raise ValueError("camera_intersection")
    return xyz[:,:2]/xyz[:,2:]*[fx,fy]+[cx-eye*dcx,cy]


def collect_lines(im,uv,search):
    hull=cv2.convexHull(uv.astype("f"),returnPoints=False).ravel()
    for i,j in zip(hull,np.roll(hull,-1)):
        p,t=uv[i],uv[j]-uv[i]
        length=np.linalg.norm(t)
        if length<9: continue
        normal=np.array([-t[1],t[0]])/length
        # Fit an entire projected straight segment. A pointwise nearest edge
        # can migrate between foreground print, silhouette and desk texture.
        f=np.linspace(.10,.90,min(120,max(12,int(length*.8))))
        grid=np.arange(-search,search+.01,.125 if search<=1.5 else .25)
        tilt=np.linspace(-min(5.,.05*length,search),min(5.,.05*length,search),15)
        a,b=np.meshgrid(grid,tilt)
        offsets=a.ravel()[:,None]+b.ravel()[:,None]*(f-.5)
        coords=p+f[:,None]*t+offsets[:,:,None]*normal
        def sample(sign):
            return cv2.remap(im,(coords+sign*.55*normal).astype("f"),None,
                             cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
        diff=sample(1)-sample(-1)
        score=np.abs(diff).clip(0,80).mean(axis=1)+.8*np.abs(diff.mean(axis=1))
        prom=score-np.median(score)
        objective=prom-2.5*(a.ravel()/search)**2-.7*(b.ravel()/max(1,tilt[-1]))**2
        k=objective.argmax()
        if prom[k]<2. or abs(a.ravel()[k])>=search: continue
        # Average the upper lobe, not just the best quantized hypothesis.
        support=(np.abs(a.ravel()-a.ravel()[k])<=.50)&(np.abs(b.ravel()-b.ravel()[k])<=.8)
        weight=np.exp((objective[support]-objective[k])/max(.3,prom[k]*.08))
        picked=np.average(coords[support],axis=0,weights=weight)
        if (np.min(picked)<1 or np.max(picked[:,0])>im.shape[1]-2 or
            np.max(picked[:,1])>im.shape[0]-2): continue
        yield i,j,normal,f,picked,float(prom[k])


def fit_visible_hull(images,q0,basis,n,b,cam,side):
    q=q0.copy()
    margin=np.r_[12.,12.,np.deg2rad(8),np.maximum(6,.23*q0[3:5]),max(5.,.09*q0[5])]
    shallow=abs(n[2])<.72
    if not shallow:
        margin=np.r_[6.,6.,np.deg2rad(3),np.maximum(2,.06*q0[3:5]),.015*q0[5]]
    for search in ((7.,3.,1.5,1.) if shallow else (2.5,1.25,.75)):
        evidence=[]
        for eye,im in enumerate(images):
            uv=project(q,n,b,basis,cam,eye)
            evidence.extend((eye,*line) for line in collect_lines(im.astype("f"),uv,search))
        if len(evidence)<(7 if shallow else 5): raise ValueError("weak_silhouette")
        # The nearest vertical faces must contain the measured mid-height
        # points. Fix associations during each nonlinear solve.
        local=(side-q[:2])@rot(q[2])
        front=-np.sign(q[:2]@rot(q[2]))
        delta=abs(local-front*q[3:5]*.5)
        anchors=[]
        for k in (0,1):
            group=side[(delta[:,k]<delta[:,1-k])&(delta[:,k]<max(5.,.1*q[3+k]))]
            if len(group)<60: continue
            order=np.argsort(group@rot(q[2])[:,1-k])
            groups=np.array_split(group[order],10)
            anchors.append((k,front[k],np.array([np.median(g,axis=0) for g in groups])))
        def residual(x):
            proj=[project(x,n,b,basis,cam,i) for i in (0,1)]
            errors=[]
            for eye,i,j,normal,f,picked,conf in evidence:
                seg=proj[eye][i]+f[:,None]*(proj[eye][j]-proj[eye][i])
                errors.extend((((seg-picked)@normal)[[0,-1]])*min(1.,conf/10))
            for k,sg,pts in anchors:
                dev=(pts-x[:2])@rot(x[2])[:,k]-sg*x[3+k]*.5
                errors.extend(dev*cam[0]/np.linalg.norm(q[:2])*.55)
            if shallow:
                errors.append((x[5]-q0[5])*cam[0]/np.linalg.norm(q[:2]))
            else:
                errors.append((x[5]-q0[5])/max(.3,q[5]*.006))
            return np.array(errors)
        sol=least_squares(residual,q,bounds=(q0-margin,q0+margin),loss="soft_l1",
                          f_scale=.45,x_scale="jac",max_nfev=25)
        q=sol.x
    err=abs(residual(q)[:2*len(evidence)])
    cond=np.linalg.cond(sol.jac*margin)
    accepted=bool(sol.success and not sol.active_mask.any() and cond<250 and
                  np.quantile(err,.8)<.65 and np.all(q[3:]>5))
    discrepancy=float(np.max(abs(q[3:5]/q0[3:5]-1)))
    if not shallow:
        # Validate centering of the observed segment on both eyes. Do not
        # move a stable seed just because a new optimizer can converge.
        olderr=np.abs(residual(q0)[:2*len(evidence)])
        use=accepted and np.mean(err)<.8*np.mean(olderr) and discrepancy>.004
        if not use: q=q0
        accepted=bool(accepted and (use or discrepancy<.02))
    else:
        use=accepted
    return q,dict(accepted=accepted,updated=bool(use),change_fraction=discrepancy,edges=len(evidence),condition=float(cond),
                  p80_px=float(np.quantile(err,.8)),initial=q0.tolist())

