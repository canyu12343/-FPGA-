"""Observed desk and binocular edge profiles of a rigid cuboid.

Each patch has an unknown foreground and background luminance, eliminated
analytically in every step. Only the pose and a common optical spread are
shared. Geometry uses the pose Jacobian of both physical cameras. The fit
does not estimate or replace a per-pixel disparity. Proposals, not releases.
"""
from silhouette_seed_v10 import (np,cv2,geometry,unpack,need,project_jacobian,bounds)
from scipy.special import ndtr

def rims(q,table,eye,dy=0.):
    """Return every true outer segment (one incident face visible), plus creases."""
    ctr,R=geometry(q,table)
    pos=(np.array([eye*table[-1][4],0.,0.])-ctr)@R
    vis=np.array([-pos>q[3:]*.5,pos>q[3:]*.5]).T
    uv,j=project_jacobian(q,*table,eye)
    uv[:,1]+=eye*dy
    lines=[]
    for k in range(3):
        a,b=[i for i in range(3) if i!=k]
        for l in range(4):
            va,vb=vis[a,l//2],vis[b,l%2]
            if not va and not vb:continue
            i=((l//2)<<(2-a))|((l%2)<<(2-b))
            h=i|(1<<(2-k))
            lines.append((i,h,va and vb))
    return uv,j,lines

def samples(images,table,q,dy,radius,pitch,creases=False):
    pts=[]
    bins=0
    for eye,image in enumerate(images):
        uv,j,lines=rims(q,table,eye,dy)
        center=uv.mean(axis=0)
        for i,h,crease in lines:
            if crease and not creases:continue
            v=uv[h]-uv[i]
            length=np.linalg.norm(v)
            if length<5.:continue
            axis=v/length
            normal=np.array([-axis[1],axis[0]])
            if (center-uv[i])@normal<0:normal=-normal
            trim=min(.25*length,.72*radius)
            count=max(1,int((length-2.*trim)/pitch+.5))
            x0,y0,x1,y1=bounds(uv[[i,h]])+np.array([-1,-1,1,1])*int(np.ceil(radius))
            y,x=np.mgrid[max(0,y0):min(y1+1,image.shape[0]),max(0,x0):min(x1+1,image.shape[1])]
            f=x-uv[i,0]
            g=y-uv[i,1]
            along=axis[0]*f+axis[1]*g
            perp=normal[0]*f+normal[1]*g
            take=(along>=trim)&(along<length-trim)&(abs(perp)<=radius)
            if not np.any(take):continue
            s=along[take]
            d=perp[take]
            b=bins+np.minimum(count-1,((s-trim)*(count/(length-2.*trim))).astype(int))
            bins+=count
            # Normal speed at a fixed image point equals minus the edge
            # velocity interpolated at its perpendicular foot.
            tangent=s[:,None]/length
            jdist=-(normal@j[i])*(1.-tangent)-(normal@j[h])*tangent
            pts.append((b,d,image[y[take],x[take]],jdist,np.full(len(d),crease,bool),
                        np.full(len(d),eye,int)))
    need(pts and bins>=5,"insufficient_edges")
    return tuple(np.concatenate(a) for a in zip(*pts))

def normal_eq(pts,blur,cutoff,sign):
    """Robust variable projection. Eliminate two local nuisance terms per tile."""
    ids,d,Y,j,crease,eye=pts
    y=Y.astype(float)
    a=ndtr(d/blur)
    n=ids.max()+1
    def group(w):return np.bincount(ids,w,minlength=n)
    w=np.ones(len(a))
    for _ in range(3):
        c=group(w)+1.e-9
        alpha=group(a*w)/c
        mean=group(y*w)/c
        u=a-alpha[ids]
        den=group(w*u*u)+1.e-7
        gain=group(w*u*y)/den
        err=mean[ids]+gain[ids]*u-y
        if _==2:break
        noise=np.clip(np.sqrt(group(w*err**2)/c),2.5,24.)
        w=1./np.sqrt(1.+(err/(1.5*noise[ids]))**2)
    # Both foreground and background must be represented. A crease can
    # reverse polarity, but a silhouette must keep the original contrast.
    ok=(alpha>.16)&(alpha<.84)&(den>1.)&(c>=12.)
    good=ok[ids]&np.where(crease,abs(gain[ids])>=7.,sign*gain[ids]>=9.)
    need(np.count_nonzero(np.bincount(ids[good])>=10)>=5,"no_edge_contrast")
    variance=np.maximum(3.5**2,group(w*err**2)/np.maximum(c-2.,1.))
    # Avoid a saturated, sharp or extremely long edge fixing the rest.
    variance=np.maximum(variance,(gain*.045)**2)
    scale=(.3989422804014327/blur)*np.exp(-.5*(d/blur)**2)*gain[ids]
    A=np.column_stack((j,-d/blur))*scale[:,None]
    dmu=np.column_stack([group(w*x)/c for x in A.T])
    dg=np.column_stack([group(w*u*x)/den for x in A.T])
    D=A-dmu[ids]-u[:,None]*dg[ids]
    info=group(w*scale*scale)-group(w*scale)**2/c-group(w*scale*u)**2/den
    info=np.maximum(info,1.e-8)
    local=group(w*err*scale)/info
    weight=(good*w/variance[ids])/(1.+(local[ids]/cutoff)**2)
    At=D.T*weight
    solid=(~crease)&good
    counts=group(solid.astype(float))>0
    need(counts.sum()>=5 and all(np.count_nonzero(solid&(eye==i))>=25 for i in (0,1)),
         "one_eye_dominant")
    return At@D,At@err,dict(tiles=int(counts.sum()),rms=float(np.sqrt(np.mean(local[counts]**2))),
                             shift50=float(np.median(abs(local[counts]))))

def refine(images,record,creases=False,steps=13):
    table=unpack(record["table"])
    dy=record["desk"]["shift_y_px"]
    q=np.array(record["start"],float)
    origin=np.vstack([project_jacobian(q,*table,i)[0] for i in (0,1)])
    blur=1.25
    for i in range(steps):
        radius=max(3.1,min(6.,3.5*blur)) if i>=4 else 6.
        pts=samples(images,table,q,dy,radius,10.,creases and i>=4)
        H,g,diag=normal_eq(pts,blur,max(.26,1.6*.74**i),record["polarity"])
        scale=1./np.sqrt(np.maximum(np.diag(H),1.e-12))
        norm=scale[:,None]*H*scale
        cond=float(np.linalg.cond(norm))
        need(cond<1.e7,"unobserved_pose")
        delta=-scale*np.linalg.solve(norm+np.eye(7)*(.015 if i<3 else .0005),scale*g)
        j=np.concatenate([project_jacobian(q,*table,j)[1] for j in (0,1)])
        movement=np.linalg.norm(j@delta[:6],axis=1).max()
        delta*=min(1.,1.75/max(movement,1.e-6),.4/max(abs(delta[6]),1.e-6))
        q+=delta[:6]
        need(min(q[3:])>2.5 and q[5]<table[1]-3.,"degenerate_shape")
        blur=float(np.clip(blur+delta[6],.43,2.4))
        if i>=6 and movement<.002 and abs(delta[6])<.002:break
    end=np.vstack([project_jacobian(q,*table,i)[0] for i in (0,1)])
    displacement=float(np.linalg.norm(end-origin,axis=1).max())
    need(displacement<9. and np.isfinite(q).all(),"excessive_correction")
    return q, dict(diag,blur=blur,condition=cond,drift=displacement,
                   steps=i+1,last=float(movement))
