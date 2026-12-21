"""Support-independent planar metrology from registered luma and trusted FPGA Q6.

A plane candidate may come from the same disparity components as the legacy
preview. All metric fits below use the calibrated rays. Edges are constrained
by support in both cameras. A single plane never supplies a volume.
"""
import numpy as np
import cv2
from geometry_v10 import q6_regions as quality, box_face_v10 as seeds
from udp_contest_v9 import reliable

EPS=1.e-9
class Rejected(ValueError):pass

def need(q,msg):
    if not q:raise Rejected(msg)

def unit(v):
    a=np.linalg.norm(v)
    need(np.isfinite(a) and a>EPS,"singular")
    return v/a

def project(a,cam,eye=0):
    d=np.asarray(a,float)
    return ((d[...,:2]-np.array([cam["baseline_mm"]*eye,0.]))/d[...,2:]*
            [cam["fx"],cam["fy"]]+[cam["cx"]-eye*cam["d_cx"],cam["cy"]])

def rays(uv,cam):
    b=(uv-[cam["cx"],cam["cy"]])/[cam["fx"],cam["fy"]]
    return np.column_stack([b,np.ones(len(b))])

def pencil(xyd,cam):
    """For a pinhole pair, d(u,v)-dc is a plane on the normalized image."""
    A=rays(xyd[:,:2],cam)
    d=xyd[:,2]-cam["d_cx"]
    w=np.ones(len(d))
    for _ in range(5):
        v=np.linalg.solve((A.T*w)@A,(A.T*w)@d)
        dev=np.abs(d-A@v)
        sigma=max(.065,1.4826*float(np.median(dev)))
        w=1./(1.+(dev/(2.25*sigma))**2)**2
    n=unit(v)
    offset=cam["fx"]*cam["baseline_mm"]/np.linalg.norm(v)
    need(np.isfinite(offset) and offset>0 and n[2]>.22,"grazing")
    return n,offset,sigma

def tangent(n):
    v=unit(np.cross(n,[1.,0.,0.]))
    return np.column_stack((np.cross(v,n),v))

def rotate(t):
    c,s=np.cos(t),np.sin(t)
    return np.array([[c,-s],[s,c]])

def basis(p,n):
    B=tangent(n)
    uv=np.ascontiguousarray(p@B,dtype='d')
    angles=np.linspace(-np.pi/4,np.pi/4,41)
    r=seeds.extent_axes(uv,np.eye(2),np.stack([rotate(v) for v in angles]),1.25)
    return B@r

def foreground(data):
    l,r,q,c=data
    mask=quality.select(quality.observe(l,r,q,c))
    need(not np.any(mask&~reliable(q,c)),"untrusted_plane")
    g=np.where(mask[::3,::3],q[::3,::3],np.uint16(0))
    return g,mask

def patches(data,cam,cap=4):
    g,mask=foreground(data)
    pts,hits=seeds.candidates(g,3,limit=8)
    out=[]
    for h in hits:
        if h["samples"]<110 or h["coverage"]<.50 or h["ratio"]<.075:continue
        b=pts[h["mask"]]
        try:
            n,o,sig=pencil(b,cam)
            if sig>.60:continue
            # Reattach connected, consistent measurements beyond a textured gap.
            a=rays(pts[:,:2],cam)
            t=cam["fx"]*cam["baseline_mm"]*(a@n)/o+cam["d_cx"]
            y,x=(pts[:,:2]//3).astype(int).T[::-1]
            use=np.abs(pts[:,2]-t)<max(.45,3*sig)
            img=np.zeros(g.shape,"u1")
            img[y[use],x[use]]=1
            nlabels,idx=cv2.connectedComponents(cv2.dilate(img,np.ones((6,6),'u1')))
            ids=idx[y,x]
            labels=np.bincount(ids[h["mask"]&use],minlength=nlabels)
            if nlabels<2 or labels[1:].max()==0:continue
            keep=use&(ids==(1+labels[1:].argmax()))
            if keep.sum()<110:continue
            overlap=[np.count_nonzero(keep&v["ids"])/min(int(keep.sum()),int(v["ids"].sum())) for v in out]
            if max(overlap,default=0)>.64:continue
            b=pts[keep]
            n,o,sig=pencil(b,cam)
            if sig>.60:continue
            ray=rays(b[:,:2],cam)
            need((ray@n>.08).all(),"back_facing")
            p=ray*(o/(ray@n))[:,None]
            B=basis(p,n)
            xy=p@B
            lo,hi=np.percentile(xy,[1.,99.],axis=0)
            height=np.ptp(b[:,1])
            span=hi-lo
            if min(span)<4. or height<18 or span.max()/span.min()>10:continue
            pos=np.median(p,axis=0)
            scale=pos[2]/cam["fx"]
            out.append(dict(n=n,offset=o,sigma=sig,B=B,lo=lo,hi=hi,scale=scale,xyz=p,base=b,
                      ids=keep,rank=h["score"],input_clipped=h["clipped"]))
            if len(out)>=cap:break
        except (Rejected,np.linalg.LinAlgError):continue
    return out,pts,mask


def at(im,uv):
    # Subpixel profile on the *measured* image. No extrapolation beyond the raster.
    pos=np.ascontiguousarray(uv,dtype="f")
    x,y=pos[...,0],pos[...,1]
    v=cv2.remap(im,pos,None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE).astype(float)
    return v,(x>=1.)&(x<im.shape[1]-2)&(y>=1.)&(y<im.shape[0]-2)


def rim(eyes,cam,a,b,vector,span,samples=45):
    """Signed, corresponding photometric maxima in narrow perpendicular strips."""
    edge=a+np.linspace(.08,.92,samples)[:,None]*(b-a)
    along=edge[:,None]+vector[None,None,:]*span[None,:,None]
    profiles=[]
    for i,img in enumerate(eyes):
        v,ok=at(img,project(along,cam,i))
        # One shared discrete response, independent local contrast directions.
        g=.25*(v[:,4:]+2*v[:,3:-1]-2*v[:,1:-3]-v[:,:-4])
        good=ok[:,:-4]&ok[:,4:]
        profiles.append(g*good)
    l,r=profiles
    strength=np.where(l*r>0,np.minimum(abs(l),abs(r)),0.)
    valid=strength>=4.
    # Both dark-on-light and reverse edges are admissible across different parts of a rim.
    mass=np.minimum(strength/24.,1.)
    score=.65*np.mean(mass,axis=0)+.35*np.mean(valid,axis=0)
    along=span[2:-2]
    return score,along,strength


def candidate(rect,data,cam):
    """Fit a single rectangular panel on its measured plane. Keep clipping and weak edges explicit."""
    B=rect["B"].copy()
    o,n,s=rect["offset"],rect["n"],rect["scale"]
    raw=rect["xyz"]
    origin=n*o
    lo,hi=rect["lo"].copy(),rect["hi"].copy()
    support=[None]*4
    for iteration in range(3):
        use=[]
        for j in range(4):
            k=j//2
            sign=1 if j%2 else -1
            left=lo.copy()
            left[k]=lo[k] if sign<0 else hi[k]
            end=left.copy()
            end[1-k]=hi[1-k]
            a,b=origin+B@left,origin+B@end
            step=max(.20,min(.70,s*.6)) if s<1 else s*.65
            span=step*np.arange(-20,36)
            score,x,grad=rim(data[:2],cam,a,b,sign*B[:,k],span)
            soft=1/(1.+(x/(s*15))**2)
            where=int(np.argmax(score*soft))
            offset=x[where]
            around=np.abs(x-offset)<max(s*2.25,step*2.)
            votes=grad[:,around]
            weights=(votes**2).sum(axis=1)
            best=(votes**2@x[around])/np.maximum(.01,weights)
            portions=(votes.max(1)>4.)
            support[j]=dict(score=float(score[where]),fraction=float(portions.mean()),
                             offset_px=float(offset/s),used=int(portions.sum()))
            if score[where]<.26 or portions.sum()<14:continue
            t=np.linspace(.08,.92,len(grad))
            xy=left[None,:]+(end-left)*t[:,None]
            xy[:,k]+=sign*best
            uv=np.zeros((len(xy),5))
            uv[:,0]=(1 if k==0 else -1)*xy[:,1-k]
            uv[:,1+j]=1.
            err=xy[:,k]-(lo[k] if sign<0 else hi[k])
            weight=portions*np.minimum(1.,np.sqrt(weights)/28.)
            use.append((uv,err,weight))
        if not use:break
        u,e,w=[np.concatenate([a[i] for a in use]) for i in range(3)]
        # Anchor missing lines at the observed quantile while rotating about the face.
        mid=(lo+hi)*.5
        p=np.array([mid[1],mid[1],-mid[0],-mid[0]])
        u[:,0]-=u[:,1:]@p
        M=u.T*w
        delta=np.linalg.solve(M@u+np.diag([.4*(np.max(hi-lo)**2),.08,.08,.08,.08]),M@e)
        # R(theta) maps local to prior world, x' ~= x + theta*y.
        theta=-np.clip(delta[0],-.05,.05)
        B=B@rotate(theta)
        shift=mid@rotate(theta)-mid
        lo+=delta[[1,3]]+shift
        hi+=delta[[2,4]]+shift
    dims=hi-lo
    need(np.min(dims)>max(3.,10.*s),"small_panel")
    corners=np.array([lo,[hi[0],lo[1]],hi,[lo[0],hi[1]]])@B.T+origin
    l,r=[project(corners,cam,i) for i in (0,1)]
    box=np.r_[l.min(0),l.max(0)]
    clip=any(np.any(x<4.) or np.any(x>np.asarray(data[0].shape[::-1])-5) for x in (l,r))
    xy=(raw@B-lo)/dims
    keep=np.all((xy>=0.)&(xy<=1.),axis=1)
    need(keep.sum()>=80,"few_points")
    # Sparse, photometrically anchored seeds may lie only on the lettering.
    # Recheck interior coverage on raw reliable codes. A plane prediction cannot
    # turn an untrusted pixel into a measurement.
    _,_,q,c=data
    pix=cv2.fillConvexPoly(np.zeros_like(q,"u1"),np.int32(np.rint(l)),1)
    yy,xx=np.nonzero((pix>0)&reliable(q,c))
    xy0=np.column_stack((xx,yy))
    rays0=rays(xy0,cam)
    d=cam["fx"]*cam["baseline_mm"]*(rays0@n)/o+cam["d_cx"]
    consistent=np.abs(d-q[yy,xx]/64.)<max(.45,3*rect["sigma"])
    density=float(consistent.sum()/max(1,pix.sum()))
    dirs=rays0[consistent]
    local=(dirs*(o/(dirs@n))[:,None])@B
    tiles=np.clip(((local-lo)/dims*[10,6]).astype(int),0,[9,5])
    coverage=np.unique(tiles[:,0]+10*tiles[:,1]).size/60.
    edges=sum(v["score"]>=.3 and v["fraction"]>=.48 for v in support)
    ok=bool(not clip and coverage>=.6 and density>.20 and edges==4 and keep.mean()>=.90)
    # A measured visible-surface centroid and the fitted panel centre are distinct.
    sel=rect["base"][keep]
    z=cam["fx"]*cam["baseline_mm"]/(sel[:,2]-cam["d_cx"])
    xyz=(rays(sel[:,:2],cam)*z[:,None]).mean(0)
    return dict(corners=corners,axes=B,n=n,lo=lo,hi=hi,dims=dims,offset=o,scale=s,
           sig=rect["sigma"],l=l,r=r,edge=support,good=edges,clipped=clip,supported=ok,
           density=density,coverage=float(coverage),npts=len(sel),xyz=xyz,uv=sel[:,:2].mean(0),roi=box)


def report(v):
    return dict(density=v["density"],coverage=v["coverage"],n=v["npts"],edges=v["good"],clipped=v["clipped"],
                supported=v["supported"],rims=v["edge"],normal=v["n"].tolist(),sigma_px=v["sig"],
                xyz=v["xyz"].tolist(),uv=v["uv"].tolist(),roi=v["roi"].tolist(),
                corners=v["corners"].tolist(),observed_extent=v["dims"].tolist())


def outside(a,b,n,t,cam):
    out=[]
    for eye in range(2):
        u,v,h=project(np.stack([a,b,a+n*t]),cam,eye)
        e=v-u
        out.append(abs((h-u)@np.array([e[1],-e[0]]))/max(EPS,np.linalg.norm(e)))
    return min(out)


def walls(face,data,cam,mask):
    """Only an adjacent face with independent Q6 support can constrain thickness."""
    l,r,q,c=data
    n,axes=face["n"],face["axes"]
    h,w=q.shape
    y,x=np.nonzero(mask)
    ray=rays(np.column_stack([x,y]),cam)
    d=q[y,x]/64.-cam["d_cx"]
    z=cam["fx"]*cam["baseline_mm"]/np.maximum(.25,d)
    points=ray*z[:,None]
    m=(points-face["corners"][0])@n
    lo=face["lo"]
    dims=face["dims"]
    s=face["scale"]
    out=[]
    for k in range(4):
        axis=k//2
        sign=1 if k%2 else -1
        edge=axes[:,1-axis]
        e=axes[:,axis]*sign
        origin=face["corners"][0]+(axes[:,axis]*dims[axis] if sign>0 else 0.)
        end=origin+edge*dims[1-axis]
        seen=min(float((eye-origin)@e) for eye in (np.zeros(3),np.array([cam["baseline_mm"],0,0])))
        if seen<.025*origin[2]:continue
        # Side-plane error, including projection of Q6 scatter onto the normal.
        offset=points-origin
        u=offset@edge/dims[1-axis]
        dist=np.abs(offset@e)
        tol=2.*z/cam["fx"]+seen*(max(.20,2.*face["sig"])/np.maximum(d,1.))
        valid=((u>.04)&(u<.96)&(m>4*s)&(m<3.*max(dims))&(dist<tol+.02*m))
        if valid.sum()<28:continue
        U,T=u[valid],m[valid]
        # Connect support outward from the visible seam. A second object behind
        # the panel cannot extend the thickness by an unsupported gap.
        step=max(1.,4*s)
        binc=np.bincount(np.int32(T/step))
        busy=np.flatnonzero(binc>=2)
        if len(busy)<3 or busy[0]>5:continue
        splits=np.flatnonzero(np.diff(busy)>3)
        edge_bin=busy[splits[0]] if len(splits) else busy[-1]
        use=T<step*(edge_bin+1)
        if use.sum()<28:continue
        U,T=U[use],T[use]
        last=np.percentile(T,97)
        side=outside(origin,end,n,last,cam)
        if side<6 or last<8*s:continue
        occ=np.unique(np.clip((U*6).astype(int),0,5)+6*np.clip((T/last*5).astype(int),0,4))
        if len(occ)<12 or len(set(occ%6))<5 or len(set(occ//6))<4:continue
        far=T>.70*last
        if np.count_nonzero(far)<10 or np.ptp(U[far])<.35:continue
        step=max(.2,.65*last/side)
        band=last+np.arange(-12,24)*step
        score,ds,_=rim((l,r),cam,origin,end,n,band,61)
        penalty=1.+((ds-last)/max(.25*last,step*4))**2
        qual=score/penalty
        j=int(np.argmax(qual))
        if score[j]<.28 or qual[j]<.17:continue
        region=(abs(ds-ds[j])<=step*2.1)&(score>.30*score[j])
        t=float(np.average(ds[region],weights=score[region]**2))
        if t<last*.85 or t>last*1.55 or outside(origin,end,n,t,cam)<6.:continue
        ends=np.stack([origin,end])+n*t
        if any((v<3).any() or (v>[w-4,h-4]).any() for v in [project(ends,cam,i) for i in (0,1)]):continue
        out.append(dict(k=k,n=int(len(T)),extent=t,strip_px=float(side),sparse_p97=float(last),
                        cells=len(occ),score=float(score[j]),quality=float(qual[j])))
    return sorted(out,key=lambda s:-s["quality"])


def closed(face,sides,cam):
    from .measure import geometry
    need(face["supported"],"incomplete_rims")
    need(bool(sides),"no_second_face")
    t=sides[0]["extent"]
    if len(sides)>1:need(abs(sides[1]["extent"]-t)<max(2*face["scale"],.08*t),"back_disagrees")
    a=face["corners"]
    axes=np.stack([a[1]-a[0],a[3]-a[0],face["n"]*t])
    length=np.linalg.norm(axes,axis=1)
    order=np.argsort(-abs(axes[:,1])/length)
    v=order[0]
    need(abs(axes[v,1])/length[v]>.76,"ambiguous_height")
    # Binary corner order used by the shared metrology checker.
    code=np.column_stack([(np.arange(8)&b)>0 for b in (1,2,4)])
    vertices=a[0]+code@axes[order]
    return geometry(length[order[[1,2,0]]],vertices,cam)


def evaluate(data,cam):
    need(data[2].shape==(480,640),"VGA_only")
    patches0,_,mask=patches(data,cam)
    models=[]
    for rect in patches0:
        try:
            face=candidate(rect,data,cam)
        except Rejected:continue
        sides=walls(face,data,cam,mask) if face["good"]>=3 else []
        try:
            box=closed(face,sides,cam)
            why="two_planes"
        except Rejected as ex:
            box=None
            why=str(ex)
        models.append(dict(panel=report(face),sides=sides,box=box,reason=why))
    # Rank by the original (pre-fit) support. Avoid picking an unrelated,
    # smaller object merely because it returned more complete dimensions.
    if not models:return dict(reason="no_plane",surface=dict(found=False))
    win=models[0]
    row=win["panel"]
    credible=bool(row["supported"] and win["box"] is not None)
    loc=dict(found=False,reason=win["reason"])
    if credible:loc=dict(found=True,roi=row["roi"],uv=row["uv"],xyz=row["xyz"],
                          range_mm=float(np.linalg.norm(row["xyz"])),method="paired_planes")
    return dict(win,surface=loc,alternative=[dict(panel=v["panel"],reason=v["reason"]) for v in models[1:]],
                assumption="upright",state="diagnostic" if credible else "partial")
