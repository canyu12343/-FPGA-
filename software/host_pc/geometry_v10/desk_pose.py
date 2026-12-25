"""Robust two-eye support and Q6 constrained initialization on an empty rig."""
from silhouette_seed_v10 import unpack,project_jacobian,need,FAIL,np,cv2,bounds,reliable
from tangent_cuboid_v9 import supports,rot
from rigid_kernels_v9 import entering
from scipy.optimize import least_squares

def section(im,background,box,sigma):
    """Choose the connected change around the proposal including dimmer sides.

    The signal near an outer edge must change from the registered background.
    No brightness sign, face albedo, aspect or physical dimensions are assumed.
    """
    x,y,x1,y1=box
    d=min(200,max((x1-x),(y1-y),32))
    x0,y0=max(0,x-d),max(0,y-d)
    sl=np.s_[y0:y1+d+1,x0:x1+d+1]
    delta=cv2.GaussianBlur(im[sl].astype("f")-background[sl],(3,3),.62)
    mag=abs(delta)
    floor=max(3.6*sigma,5.5)
    coherent=(mag>floor).astype("u1")
    region=cv2.morphologyEx(coherent,cv2.MORPH_CLOSE,np.ones((5,5),"u1"))
    region=cv2.morphologyEx(region,cv2.MORPH_OPEN,np.ones((3,3),"u1"))
    _,ids,st,_=cv2.connectedComponentsWithStats(region,8)
    roi=np.s_[y-y0:y1-y0+1,x-x0:x1-x0+1]
    hist=np.bincount(ids[roi].ravel())
    need(len(hist)>1,"no_connected_change")
    k=1+int(hist[1:].argmax())
    col,row,w,h,n=st[k]
    need(min(col,row,region.shape[0]-row-h,region.shape[1]-col-w)>=4 and
         n>60 and n>.18*w*h,"partial_change")
    comp=(ids==k).astype("u1")
    # Fraction of nearby contrast rather than a global fraction of roof level.
    peak=cv2.dilate(cv2.GaussianBlur(mag,(3,3),.72),np.ones((5,5),"u1"))
    active=comp*(mag>=np.maximum(floor,.255*peak)).astype("u1")
    blob=cv2.morphologyEx(active,cv2.MORPH_CLOSE,np.ones((5,5),"u1"))
    blob=cv2.morphologyEx(blob,cv2.MORPH_OPEN,np.ones((3,3),"u1"))
    contours,_=cv2.findContours(blob,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
    need(len(contours)>0,"no_profile")
    path=max(contours,key=cv2.contourArea)
    hull=cv2.convexHull(path)
    need(cv2.contourArea(path)>.65*cv2.contourArea(hull) and cv2.contourArea(path)>.50*n,"nonconvex")
    mask=np.zeros_like(blob)
    cv2.fillConvexPoly(mask,hull,1)
    p=path[:,0].astype(float)+[x0,y0]
    # A quarter-contrast crossing of a blurred edge occurs outside the true
    # edge. Integer contour sampling already brings it about half a pixel in.
    border=sum(np.roll(p,i,axis=0) for i in range(-2,3))*.2
    return dict(vertices=border,sl=sl,dist=cv2.distanceTransform(mask,cv2.DIST_L2,5))

def samples(q,c,o,sc,sd):
    n,b,basis,(fx,fy,cx,cy,B,dc)=sc
    fb=fx*B
    s=o["sl"]
    mask=o["dist"]
    y,x=np.nonzero((mask>=min(5.,max(2.3,mask.max()*.46)))&reliable(q[s],c[s]))
    y+=s[0].start
    x+=s[1].start
    rays=np.column_stack(((x-cx)/fx,(y-cy)/fy,np.ones(len(y))))
    d=q[y,x].astype(float)/64.-dc
    desk=-fb*(rays@n)/b
    use=np.flatnonzero((d>fb/5500.)&(d<fb/135.)&(d>desk+max(.035,1.5*sd)))
    need(len(use)>=8,"no_elevated_depth")
    if len(use)>800:use=use[np.linspace(0,len(use)-1,800,dtype=int)]
    return rays[use]@basis,rays[use]@n,fb,b,d[use]

def starters(dirs,planes,sc):
    """Enumerate yaw without imposing a preferred aspect, height or position."""
    n,b,basis,cam=sc
    dot=planes@n
    rhs=dot*b
    rhs[len(dirs):]+=planes[len(dirs):,0]*cam[4]
    theta=np.arange(90)*np.pi/180.
    flat=planes@basis
    R=np.stack([rot(t) for t in theta])
    Z=np.broadcast_to(flat,(len(R),len(flat),2))
    H=np.broadcast_to(np.minimum(dot,0.)[None,:,None],Z.shape[:2]+(1,))
    A=np.concatenate((Z,-.5*np.abs(Z@R),H),axis=-1)
    At=A.transpose(0,2,1)
    params=np.linalg.solve(At@A+np.eye(5)*1.e-9,(At@rhs)[:,:,None])[:,:,0]
    z=params[:,:2]@basis[2]+n[2]*(params[:,4]*.5-b)
    ok=(params[:,2:].min(1)>3.)&(params[:,4]<b-3.)&(z>130.)&(z<5600.)
    return np.column_stack((params[:,:2],theta,params[:,2:]))[ok]

class Consensus:
    """Envelope tangencies with a bounded influence for noisy measured rays."""
    def __init__(self,sc,dirs,target,dy,sample,sd):
        self.sc,self.dirs,self.target,self.dy=sc,dirs,target,dy
        self.args,self.observed=sample[:4],sample[4]
        self.scale=max(.075,sd)
        self.w=.55*np.sqrt(len(dirs)/len(self.observed))
        self.q=None
    def calculate(self,p):
        if self.q is not None and np.array_equal(p,self.q):return
        self.q=None
        rows,grads=[],[]
        for e in range(2):
            uv,j=project_jacobian(p,*self.sc,e)
            val=(uv+[0.,e*self.dy])@self.dirs.T
            a=val.argmin(0)
            rows.append(val[a,np.arange(len(a))]-self.target[e])
            grads.append(np.einsum('ij,ijk->ik',self.dirs,j[a]))
        pred,J=entering(p,*self.args)
        offset=np.tanh((pred-self.observed)/(3.*self.scale))
        rows.append(3.*self.w*offset)
        grads.append((self.w/self.scale)*(1.-offset*offset)[:,None]*J)
        self.vector=np.concatenate(rows)
        self.J=np.concatenate(grads)
        self.q=p.copy()
    def value(self,p):
        self.calculate(p)
        return self.vector.copy()
    def jac(self,p):
        self.calculate(p)
        return self.J.copy()
    def score(self,p):
        a=self.value(p)
        return float(np.mean(np.hypot(.58,a)-.58))

def proposals(images,q,c,rec,blank):
    sc=unpack(rec["table"])
    sides=[section(a,b,roi,k["noise"]) for a,b,roi,k in zip(images,blank,rec["boxes"],rec["reference"])]
    shift=rec["desk"]["shift_y_px"]
    dirs,planes,target=supports(sides,sc[-1],shift)
    sample=samples(q,c,sides[0],sc,rec["sigma"])
    fun=Consensus(sc,dirs,target,shift,sample,rec["sigma"])
    init=np.array(rec["start"])
    starts=list(starters(dirs,planes,sc))
    starts.sort(key=fun.score)
    selected=[]
    for x in starts:
        if all(abs(np.sin(2.*(x[2]-v[2])))>.29 or abs(x[5]-v[5])>.22*max(x[5],v[5]) for v in selected):
            selected.append(x)
        if len(selected)>=4:break
    selected.append(init)
    best=[]
    for p in selected:
        try:
            sol=least_squares(fun.value,p,jac=fun.jac,loss="soft_l1",f_scale=.58,
                    x_scale="jac",max_nfev=36,bounds=([-np.inf]*3+[3.]*3,[np.inf]*5+[sc[1]-3.]))
            if not sol.success:continue
            a=sol.x
            if any(abs(np.sin(2.*(a[2]-u[1][2])))<.02 and
               max(abs(np.r_[np.sort(a[3:5]),a[5]]-np.r_[np.sort(u[1][3:5]),u[1][5]]))<1. for u in best):continue
            best.append((fun.score(a),a))
        except FAIL:continue
    need(len(best),"ambiguous_envelope")
    best.sort(key=lambda z:z[0])
    return best,dict(initial=fun.score(init),support=[a for a,p in best],samples=int(len(sample[-1])),
                     boxes=[bounds(x["vertices"]).tolist() for x in sides])

