"""Rigid cuboid estimation with a shared pose, block radiances and stereo face checks.

The texture constraints are single statistics of Q6-confirmed elevated patches.
They do not create per-pixel depths or change position evidence. As a separate
control, the original outer-only likelihood is solved with the same witnesses.
"""
from patch_radiance_v10 import (np,cv2,unpack,geometry,prepare,eye_loss,need,FAIL,
                                 sensitivity,panels,project_jacobian,fit as patch_fit)
from local_radiance_v10 import fit as local_fit
from rigid_stereo_fit_v9 import observations,constraint,optimize
from desk_band_v10 import align
from band_outline_v10 import trial
from relief_pair_v10 import diagnostics
from cuboid_review_v10 import proposal_seeds
from stereo_location_v10 import distributed

def supports(images,q6,c,cam,rec):
    choices={}
    loc=rec["location"]
    raw=proposal_seeds(images,q6,c,cam,rec)
    if "observed" in raw:
        try:choices["surface"]=align(images,q6,c,raw["observed"])
        except FAIL:pass
    try:choices["edges"]=trial(images,q6,c,cam,loc)
    except FAIL:pass
    return choices

def finish(poses,scene,info,terms,seed,z,f,eyes,obs):
    p=poses[:6]
    residual=[constraint(p,scene,x)[0] for x in obs]
    limit=0.
    for e,o in enumerate(eyes):
        uv,faces=panels(p,*scene,e)
        need(len(faces)==len(o["faces"]) and all(np.array_equal(x,y) for x,y in zip(faces,o["faces"])),
             "different_visibility")
        limit=max(limit,float(np.max(np.linalg.norm(uv-project_jacobian(seed,*scene,e)[0],axis=1))))
    need(limit<=5.,"correction_exceeds_support")
    return p,dict(info,blur=float(poses[6]),shift_px=limit,face_residuals=residual,
                  sensitivity=sensitivity(terms,p))

def joint(images,record,observed,p0,blur):
    """Minimise image and registered patch residuals without changing the frame."""
    scene=unpack(record["table"])
    z=geometry(p0,scene)[0][2]
    f=scene[-1][0]
    sz=z/f
    scale=np.r_[sz,sz,sz/max(p0[3:]),sz,sz,sz,.25]
    eyes=[prepare(im,p0,scene,e,record["desk"]["shift_y_px"]) for e,im in enumerate(images)]
    def objective(p):
        need(min(p[3:6])>2.5 and scene[1]-p[5]>3. and .42<p[6]<2.25 and np.isfinite(p).all(),"outside_pose")
        terms=[eye_loss(o,p,scene,e) for e,o in enumerate(eyes)]
        # Adjacent 3x3 blocks are not independent. Deflate the image
        # information on a 2x2 group of tiles relative to face observations.
        for t in terms:
            for key in ("value","info","grad"):t[key]/=4.
            t["cluster"]/=4.
        for obs in observed:
            err,j=constraint(p[:6],scene,obs)
            weight=1./np.sqrt(1.+(err/3.)**2)
            terms.append(dict(value=9.*(1./weight-1.),grad=weight*err*j,info=weight*np.outer(j,j),
                              cluster=max(weight,(err*weight)**2)*np.outer(j,j)))
        return sum(t["value"] for t in terms),sum(t["grad"] for t in terms),sum(t["info"] for t in terms),terms
    t=np.r_[p0,blur]
    loss,g,H,terms=objective(t)
    total=loss
    d=.01
    settled=False
    for i in range(18):
        gram=H*scale[:,None]*scale
        step=-np.linalg.solve(gram+np.diag(np.maximum(.2,np.diag(gram))*d),g*scale)
        drift=float(max(abs(step)))
        if drift<.0008 and d<.35:
            settled=True
            break
        candidate=t+scale*step/max(1.,drift)
        try:x,u,B,extra=objective(candidate)
        except FAIL:
            d*=6.
            continue
        if x>=loss:
            d*=6.
            continue
        t,loss,g,H,terms=candidate,x,u,B,extra
        d=max(.0001,d/3.)
    info=dict(converged=settled,steps=i+1,gain=float(total-loss))
    return finish(t,scene,info,terms,p0,z,f,eyes,observed)

def evidence(images,q,c,record,p):
    data=diagnostics(images,q,c,record,p)
    return dict(distributed=distributed(data),depth=data["depth"],position=data["position"])

def estimate(images,q,c,s,*,secondary=True):
    sc=unpack(s["table"])
    pose=np.array(s["start"],float)
    out={}
    def keep(k,t,d):
        out[k]=dict(q=t.tolist(),stats=d)
        try:out[k]["proof"]=evidence(images,q,c,s,t)
        except FAIL as exc:out[k]["rejection"]=str(exc)
    keep("entry",pose,{})
    for method,fn in (("tiles",patch_fit),("profile",local_fit)):
        try:
            pp,data=fn(images,s)
            keep(method,pp,data)
        except FAIL as exc:out[method]=dict(reason=str(exc) or type(exc).__name__)
    if not secondary:return out
    src=out["tiles"] if "q" in out["tiles"] else out["profile"]
    seed=np.array(src.get("q",s["start"]))
    blur=src.get("stats",{}).get("blur",1.)
    try:
        obs,bad=observations(images,q,c,sc,seed,s["sigma"],s["desk"])
        out.update(observations=obs,unsupported=bad)
    except FAIL as exc:
        out["reason"]=str(exc)
        return out
    if not obs:return out
    for label in ("joint","border"):
        try:
            if label=="joint":p,stats=joint(images,s,obs,seed,blur)
            else:p,stats=optimize(images,seed,sc,s["desk"],obs,mode="consensus")
            keep(label,p,stats)
        except FAIL as exc:out[label]=dict(reason=str(exc) or type(exc).__name__)
    return out
