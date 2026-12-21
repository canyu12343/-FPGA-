"""Two deliberately linked stereo exposures of one rigid cuboid on its base.

The only shared unknowns are footprint length, width and height, in mm. The
two desk frames, image textures, PSF, translations and headings are distinct.
No pixels or disparities are transferred between frames. This is an offline
cross-check. It cannot authorize a size, or replace the observed XYZ.
"""
from .profiled_panels import (np,setup,eye_term,geometry,unpack,need,FAIL,
                              constraint,observations,panels,project_jacobian,evidence)
from patch_radiance_v10 import prepare,eye_loss
from shape_policy_v10 import assess,order,spans,uniform
from silhouette_seed_v10 import check_planes
from contest_geometry_v9 import camera_ok
from dataclasses import dataclass

MODEL="independent_poses_shared_spans_v1"

@dataclass(frozen=True)
class Input:
    planes:tuple
    cam:dict
    position:dict
    bank:dict

def view(v,mode):
    l,r,q,c=v.planes
    camera_ok(v.cam)
    check_planes((l,r),q,c)
    need(v.position["found"],"unlocated")
    for source,key,_ in order(v.bank):
        s=v.bank[source]["seed"]
        t=v.bank[source]["result"]
        item=t[key]
        try:
            assess(v.position,v.cam,q.shape,s,item)
            break
        except FAIL:pass
    else:raise ValueError("no_anchored_pose")
    sc=unpack(s["table"])
    p0=np.array(item["q"],float)
    center,R=geometry(p0,sc)
    incidence=np.abs(R.T@center)/np.linalg.norm(center)
    incidence[:2]=np.sort(incidence[:2])
    need(min(p0[3:6])>2.5 and center[2]>135.,"invalid_start")
    mm=center[2]/sc[-1][0]
    blur=float(item["stats"].get("blur",1.))
    if not .45<blur<1.85:blur=1.
    dy=s["desk"]["shift_y_px"]
    method=mode
    if mode=="adaptive":method="tiles" if uniform(t) else "rims"
    if method=="rims":
        eyes=[setup(im,p0,sc,e,dy,False) for e,im in enumerate((l,r))]
        need(eyes[0]["contrast"]*eyes[1]["contrast"]>0.,"different_polarity")
    elif method=="tiles":eyes=[prepare(im,p0,sc,e,dy) for e,im in enumerate((l,r))]
    else:raise ValueError("unknown_likelihood")
    try:facets,_=observations((l,r),q,c,sc,p0,s["sigma"],s["desk"])
    except FAIL:facets=[]
    return dict(samples=v,s=s,p=p0,blur=blur,source=source,start=key,method=method,eyes=eyes,scene=sc,
                mm=mm,incidence=incidence,facets=facets,
                size=spans(p0),perm=[3,4,5] if p0[3]>=p0[4] else [4,3,5])

def project(i,p):
    # J maps (L,W,H, x0,y0,theta0,blur0, x1,y1,theta1,blur1)
    # to that desk's (x,y,theta,span0,span1,H,blur), without reorienting
    # the local axes or invalidating the indexing of observed planes.
    j=np.zeros((7,11))
    j[p["perm"],np.arange(3)]=1.
    j[[0,1,2,6],3+4*i+np.arange(4)]=1.
    return j

def start(a,b):
    need(np.arccos(np.clip(a["incidence"]@b["incidence"],-1.,1.))>=np.deg2rad(5.),"redundant_view")
    d=np.abs(a["size"]-b["size"])
    mm=np.hypot(a["mm"],b["mm"])
    need(np.all(d<=3.*mm+.10*np.minimum(a["size"],b["size"])),"different_extents")
    def nuisance(v):return np.r_[v["p"][:3],v["blur"]]
    def scale(v):
        u=v["mm"]
        return np.r_[u,u,u/max(v["size"]),.25]
    q=np.r_[.5*(a["size"]+b["size"]),nuisance(a),nuisance(b)]
    unit=np.r_[np.full(3,min(a["mm"],b["mm"])),scale(a),scale(b)]
    return q,unit

def evaluate(p,v):
    sc=v["scene"]
    need(min(p[3:6])>2.5 and sc[1]>p[5]+3. and np.isfinite(p).all() and .43<p[6]<2.,"bad_shape")
    tiled=v["method"]=="tiles"
    loss=eye_loss if tiled else eye_term
    data=[loss(o,p,sc,e) for e,o in enumerate(v["eyes"])]
    for item in data:
        if tiled:need(item["profile_change"]<.10,"intensity_not_converged")
        # Rims have overlapping nine-sample scans, not independent pixels.
        if not tiled:
            for k in ("value","grad","info"):item[k]/=3.
            item["cluster"]/=9.
    for obs in v["facets"]:
        residual,jac=constraint(p[:6],sc,obs)
        w=1./np.hypot(1.,residual/2.5)
        curv=np.outer(jac,jac)
        data.append(dict(value=6.25*(1./w-1.),grad=w*residual*jac,
                         info=w*curv,cluster=max(w,(w*residual)**2)*curv))
    return dict(**{k:sum(a[k] for a in data) for k in ("value","grad","info","cluster")},
                eye_costs=[a["value"] for a in data[:2]])

def coupled(q,views,maps):
    d=[evaluate(j@q,v) for v,j in zip(views,maps)]
    return dict(loss=sum(a["value"] for a in d),g=sum(j.T@a["grad"] for j,a in zip(maps,d)),
                H=sum(j.T@a["info"]@j for j,a in zip(maps,d)),
                scatter=sum(j.T@a["cluster"]@j for j,a in zip(maps,d)),per_view=d)

def fit(views):
    q,unit=start(*views)
    maps=[project(i,v) for i,v in enumerate(views)]
    state=coupled(q,views,maps)
    initial=state["loss"]
    initial_cameras=[d["value"] for d in state["per_view"]]
    lm=.01
    stable=False
    gains=0
    for i in range(30):
        h=state["H"]*unit[:,None]*unit
        step=-np.linalg.solve(h+np.diag(lm*np.maximum(np.diag(h),.05)),state["g"]*unit)
        mag=max(abs(step))
        if mag<=.001 and lm<.5:
            stable=True
            break
        test=q+unit*step/max(1.,mag/1.25)
        try:proposal=coupled(test,views,maps)
        except FAIL:
            lm*=5.
            continue
        improvement=state["loss"]-proposal["loss"]
        if improvement<=0.:
            lm*=5.
            if lm>125.:break
            continue
        q,state=test,proposal
        gains+=1
        if lm<.5 and mag<.015 and improvement<.001:
            stable=True
            break
        lm=max(.0001,lm/3.)
    need(gains>0 and np.isfinite(q).all(),"unconstrained")
    W=np.linalg.inv(state["H"])[:3]
    covariance=W@state["scatter"]@W.T
    relative=np.vstack([np.eye(3),np.ones(3)])/q[:3]
    sigma=100.*np.sqrt(np.maximum(0.,np.diag(relative@covariance@relative.T)))
    need(np.isfinite(sigma).all() and sigma.min()>0.,"bad_covariance")
    if q[1]>q[0]:sigma=sigma[[1,0,2,3]]
    status=dict(steps=i+1,converged=stable,accepted=gains,gain=float(initial-state["loss"]),
                per_view_gain=[float(a-d["value"]) for a,d in zip(initial_cameras,state["per_view"])],
                sensitivity_pct=sigma.tolist())
    return [j@q for j in maps],status

def examine(v,p):
    v0=v["samples"]
    l,r,q,c=v0.planes
    sc=v["scene"]
    delta=0.
    for e,o in enumerate(v["eyes"]):
        uv,fs=panels(p[:6],*sc,e)
        need(len(fs)==len(o["faces"]) and all(np.array_equal(a,b) for a,b in zip(fs,o["faces"])),
             "occlusion_change")
        old=project_jacobian(v["p"],*sc,e)[0]
        delta=max(delta,float(np.max(np.linalg.norm(uv-old,axis=1))))
    need(delta<5.,"outside_fitted_band")
    model=assess(v0.position,v0.cam,q.shape,v["s"],dict(q=p[:6]))
    a=evidence((l,r),q,c,v["s"],p[:6])
    residual=[float(constraint(p[:6],sc,m)[0]) for m in v["facets"]]
    return dict(candidate=dict(model,model="two_views",basis="rigid",source=v["source"]),
                state="diagnostic",field_verified=False,reason="paired_views_only",
                shift_px=delta,blur=float(p[6]),start=v["start"],method=v["method"],
                supported=bool(a["distributed"]),coverage=float(a["depth"]["coverage"]),
                face_residual=residual,params=p[:6].tolist())

def solve(views,*,same_upright_object=False,mode="adaptive"):
    blank=dict(method=MODEL,field_verified=False,mode=mode,diagnostic_only=True)
    try:
        need(same_upright_object is True and len(views)==2,"unlinked_views")
        need(not all(np.array_equal(a,b) for a,b in zip(views[0].planes,views[1].planes)),"duplicate_packet")
        obs=[view(v,mode) for v in views]
        params,info=fit(obs)
        items=[examine(v,p) for v,p in zip(obs,params)]
        need(items[0]["candidate"]["spans_mm"]==items[1]["candidate"]["spans_mm"],"different_dimensions")
        cautions=[]
        if not info["converged"]:cautions.append("iteration_limit")
        if not all(v["supported"] and v["coverage"]>=.40 for v in items):cautions.append("weak_depth")
        if not all(.46<v["blur"]<1.65 for v in items):cautions.append("weak_psf")
        if not all(abs(r)<=3.5 for v in items for r in v["face_residual"]):cautions.append("face_conflict")
        return dict(blank,items=items,fit=info,cautions=cautions,state="diagnostic")
    except FAIL as exc:return dict(blank,state="unresolved",reason=str(exc) or type(exc).__name__)
