"""Geometric test for an unresolved, shallow region at long range.

The two rectified views propose an island. Fit only the surrounding tabletop
and one residual binocular translation. The output XYZ is the centre of
observed trusted left Q6 samples. Elevation evidence cannot generate a depth.
"""
from workstation_depth_v9 import np,cv2
from observation_map_v9 import table,STEP,coords,appearance,regions
from udp_contest_v9 import reliable
from contest_geometry_v9 import camera_ok
from plane_model_v7 import mad
from distributed_desk_v9 import take
from stereo_support_v9 import register
from surface_consensus_v9 import locate as prior
from surface_realtime_v9 import FAIL
from surface_ops_v9 import native
from statistics import NormalDist
import math,time
METHOD="q6_relief_v9.7"
KEYS=("fx","fy","cx","cy","baseline_mm","d_cx")
ALPHA=.001
# Max 2 attempts. One sided, control the family under the nominal model.
Z=NormalDist().inv_cdf(1.-ALPHA/2.)


def proposals(pair,q,c,cam):
    camera_ok(cam)
    if (q.ndim!=2 or c.shape!=q.shape or q.dtype!="<u2" or c.dtype!="u1" or
            len(pair)!=2 or any(k.shape!=q.shape or k.dtype!="u1" for k in pair)
            or any(s%STEP for s in q.shape)):raise ValueError("invalid_inputs")
    cfg=tuple(cam[k] for k in KEYS)
    p,noise,_,points,b=table(q,c,cfg)
    u,v=coords(*q.shape,*cfg[:4],STEP,(STEP-1)*.5)
    surface=p[0]*u[None,:]+p[1]*v[:,None]+p[2]
    sl=np.s_[STEP//2::STEP,STEP//2::STEP]
    ok=reliable(q[sl],c[sl])&(abs(q[sl]/64.-cfg[-1]-surface)<2.5*noise)
    signal,spread=appearance(pair,surface,ok,cfg[-1])
    n=-p/np.linalg.norm(p)
    side=np.cross(n,[1.,0.,0.])
    side/=np.linalg.norm(side)
    scene=(n,b,np.column_stack((side,np.cross(n,side))),cfg)
    for m in regions(signal,spread):
        x,y,w,h=[k*STEP for k in cv2.boundingRect(m)]
        if max(w,h)>160 or min(w,h)<12:continue
        yield scene,noise,points,(x,y,x+w-1,y+h-1),m


def crop(pair,ys,xs,k,scale):
    h,w=pair[0].shape
    y0=max(0,int(ys.min())-12);y1=min(h,int(ys.max())+13)
    x0=max(0,int(min(xs.min(),(xs-k).min()))-12)
    x1=min(w,int(max(xs.max(),(xs-k).max()))+13)
    work=[cv2.GaussianBlur(im[y0:y1,x0:x1].astype("f"),(9,9),scale) for im in pair]
    ij=tuple(((ys-y0)*(x1-x0)+col-x0)[:,None]+np.arange(-6,7) for col in (xs,xs-k))
    return work,ij


def analyze(pair,y,x,plane,coeff,vertical,scale):
    fx,fy,cx,cy,B,dc=coeff
    h,w=pair[0].shape
    d=(x-cx)*(plane[0]/fx)+(y-cy)*(plane[1]/fy)+plane[2]+dc
    k=np.rint(d).astype(int)
    ok=(y>=6)&(y<h-6)&(x>=8)&(x<w-8)&(x-k>=8)&(x-k<w-8)
    ix=np.flatnonzero(ok)
    if len(ix)<100 or len(ix)<.94*len(x):raise ValueError("insufficient_overlap")
    if len(ix)>3000:ix=ix[np.linspace(0,len(ix)-1,3000,dtype=int)]
    y,x,k,d=[a[ix] for a in (y,x,k,d)]
    work,addr=crop(pair,y,x,k,scale)
    norm=2.-plane[0]/fx
    offset=0.
    if not 1.5<norm<2.5:raise ValueError("table_orientation")
    for iteration in range(12):
        t=(d-k+offset-.5*vertical*plane[1]/fy)/norm
        l,g,vl=take(work[0],addr[0],t,-.5*vertical)
        r,h1,vr=take(work[1],addr[1],-t,.5*vertical)
        if min(l.std(),r.std())<3.:raise ValueError("uniform_view")
        gain=l.std()/r.std()
        if not .6<gain<1.65:raise ValueError("exposure_ratio")
        residual=l-gain*r
        residual-=np.median(residual)
        scale0=max(.75,float(mad(residual)))
        weight=1./(1.+(residual/(2.8*scale0))**2)
        gradient=(g+gain*h1)/norm
        J=np.column_stack((gradient,np.ones(len(x)),l+gain*r-l.mean()-gain*r.mean()))
        H=J.T@(weight[:,None]*J)
        if np.linalg.cond(H)>1.e6:raise ValueError("flat_translation")
        W=np.linalg.solve(H,J.T*weight)
        step=-W@residual
        if not np.isfinite(step).all() or abs(step[0]+offset)>.65:raise ValueError("too_far_from_table")
        if abs(step[0])<=.0002:break
        offset+=step[0]
    else:raise ValueError("translation_convergence")
    error=J@step+residual
    block=(y//5)*(1+w//5)+x//5
    influence=np.bincount(block,weights=W[0]*error)
    mass=np.bincount(block,weights=W[0]**2)
    n=float(mass.sum()**2/max(1.e-20,mass@mass))
    if n<2:raise ValueError("single_texture_patch")
    spread=float(np.sqrt(influence@influence*n/(n-1)+scale0**2*(W[0]@W[0])))
    vertical_gain=float(W[0]@(-.5*(vl+gain*vr+gradient*plane[1]/fy)))
    rho=float(np.corrcoef(l,r)[0,1])
    return dict(dx=float(offset+step[0]),sigma=spread,blocks=n,v_gain=vertical_gain,
                texture=float(np.std(l)),correlation=rho,n=len(x),scale=scale)


def evidence(pair,q,c,proposal):
    scene,noise,points,box,mask=proposal
    x,y,X,Y=box
    region=np.array([[x,y],[x,Y],[X,Y],[X,y]])
    scene,a=register(pair,q,c,scene,noise,region,nmax=3072)
    n,b,_,cam=scene
    fx,fy,cx,cy,B,dc=cam
    p=-n*(fx*B/b)
    if abs(a["shift_y_px"])>.45 or a["support"]<.7:raise ValueError("table_registration")
    x0,y0=max(x-20,0),max(y-20,0)
    x1,y1=min(X+21,q.shape[1]),min(Y+21,q.shape[0])
    area=cv2.resize(mask,(q.shape[1],q.shape[0]),interpolation=cv2.INTER_NEAREST)[y0:y1,x0:x1]
    body=cv2.erode(area,np.ones((5,5),"u1"),borderType=cv2.BORDER_CONSTANT,borderValue=0)
    broad=cv2.dilate(area,np.ones((9,9),"u1"),borderType=cv2.BORDER_CONSTANT,borderValue=0)
    outside=cv2.dilate(area,np.ones((25,25),"u1"),borderType=cv2.BORDER_CONSTANT,borderValue=0)==0
    yy,xx=np.ogrid[y0:y1,x0:x1]
    floor=(xx-cx)*(p[0]/fx)+(yy-cy)*(p[1]/fy)+p[2]
    sl=np.s_[y0:y1,x0:x1]
    disp=q[sl].astype(float)/64.-dc
    ok=reliable(q[sl],c[sl])&(disp>fx*B/4500.)&(disp<fx*B/135.)&(floor>0.)
    diff=disp-floor
    ok&=abs(diff)<max(.65,7.*noise)
    observed=(body>0)&ok
    ring=outside&ok&(abs(diff)<4.*noise)
    if observed.sum()<35 or ring.sum()<100:raise ValueError("no_raw_support")
    bias=float(np.median(diff[ring]))
    y2,x2=np.nonzero(observed)
    sizes=np.bincount((y2//6)*(1+area.shape[1]//6)+x2//6)
    active=int(np.sum(sizes>=4))
    depth=fx*B/disp[observed]
    x2+=x0;y2+=y0
    xyz=[float(np.mean(v)) for v in ((x2-cx)*depth/fx,(y2-cy)*depth/fy,depth)]
    center=float(np.median(diff[observed])-bias)
    scale=float(max(noise,mad(diff[ring]),mad(diff[observed])))
    raw=dict(median=center,dispersion=scale,elevated=int(np.sum(diff[observed]-bias>noise)),
             blocks=active,total=int(body.sum()),bias=bias,reference=int(ring.sum()))
    m,v=np.nonzero(broad)
    proof=[]
    for sigma in (.90,1.35):
        ob=analyze(pair,m+y0,v+x0,p,cam,a["shift_y_px"],sigma)
        sigma_d=math.hypot(ob["sigma"],a["sigma_px"],ob["v_gain"]*a["sigma_y_px"])
        ob.update(combined=sigma_d)
        proof.append(ob)
    return dict(found=True,kind="visible_surface",evidence="plane_relief",u=cx+fx*xyz[0]/xyz[2],
           v=cy+fy*xyz[1]/xyz[2],xyz_mm=xyz,points=len(depth),box=list(box),n=n.tolist(),
           plane_d=float(b),plane_disp=p.tolist(),support=int(points),sigma=float(noise),raw=raw,
           alignment=a,relief=proof,kernel="win64" if native() else "reference")


def valid_proof(r):
    if r.get("evidence")!="plane_relief":
        from surface_consensus_v9 import valid_proof as previous
        return previous(r)
    try:
        a,obs,raw=r["alignment"],r["relief"],r["raw"]
        if not (a["samples"]>=500 and a["regions"]>=6 and a["support"]>=.7 and
                a["correlation"]>=.65 and abs(a["shift_y_px"])<=.45 and
                min(a["sigma_px"],a["sigma_y_px"])>0 and
                r["points"]>=max(35,.35*raw["total"]) and r["points"]<=raw["total"] and
                raw["blocks"]>=4 and raw["reference"]>=100 and abs(raw["bias"])<2.*r["sigma"] and
                r["points"]>=raw["elevated"]>=12 and raw["dispersion"]>=r["sigma"]>=1./64. and
                len(obs)==2 and [v["scale"] for v in obs]==[.9,1.35]):return False
        # The scales share data. Both must pass individually. They never count
        # twice in a combined standard error. Correlated Q6 has an 11x11 footprint.
        for v in obs:
            sigma=math.hypot(v["sigma"],a["sigma_px"],v["v_gain"]*a["sigma_y_px"])
            if not (math.isclose(v["combined"],sigma,abs_tol=1.e-7) and v["sigma"]>0 and
                v["n"]>=100 and v["blocks"]>=4 and .85<=v["correlation"]<=1.000001 and
                v["texture"]>=3 and Z*max(.005,sigma)<v["dx"]<=.65):return False
        shift=.5*(obs[0]["dx"]+obs[1]["dx"])
        if abs(obs[0]["dx"]-obs[1]["dx"])>2.*max(v["combined"] for v in obs):return False
        s=raw["dispersion"]/math.sqrt(min(25.,max(1.,r["points"]/121.)))
        compatible=math.hypot(s,max(v["combined"] for v in obs))
        return (abs(shift-raw["median"])<3.*compatible and raw["median"]>-2.*s and
                raw["elevated"]>=max(12,.1*r["points"]))
    except (KeyError,TypeError,ValueError,OverflowError):return False


def rescue(pair,q,c,cam):
    from itertools import islice
    results=[]
    for candidate in islice(proposals(pair,q,c,cam),2):
        try:
            a=evidence(pair,q,c,candidate)
            if valid_proof(a):results.append(a)
        except FAIL:continue
    if len(results)==1:return results[0]
    raise ValueError("multiple_shallow_targets" if results else "unconfirmed_relief")


def locate(q,c,cam,pair):
    start=time.perf_counter()
    v=prior(q,c,cam,pair)
    if v["found"] or v.get("reason")!="no_binocular_elevation":return v
    try:v=rescue(pair,q,c,cam)
    except FAIL as error:v=dict(v,reason=str(error) or type(error).__name__)
    return dict(v,ms=(time.perf_counter()-start)*1000.)

