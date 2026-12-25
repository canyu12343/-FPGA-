"""Couple binocular edge profiles, creases and Q6-confirmed face measurements.

The profile optimizer uses actual radiance samples. Locally marginalize two
brightness parameters per strip, then share projected edge normals, yaw,
physical spans and PSF across the two cameras. Independent texture offsets
are measured on interiors seen by the two eyes and the FPGA. The candidate
is an inspection fit. No new foreground, measured points or release flag.
"""
from edge_profile_v10 import samples,normal_eq,project_jacobian,geometry,unpack,need,np
from rigid_stereo_fit_v9 import observations,constraint,FAIL
from face_bundle_v10 import evidence

METHOD="paired_profiles_v1"

def offsets(q,sc):
    return np.vstack([project_jacobian(q,*sc,e)[0] for e in (0,1)])

def fisher(H,p):
    inv=np.linalg.inv(H)
    j=np.zeros((4,7))
    for r,k in enumerate((3,4,5) if p[3]>p[4] else (4,3,5)):j[r,k]=1./p[k]
    j[3]=j[:3].sum(0)
    out=np.diag(j@inv@j.T)
    need(np.isfinite(out).all() and min(out)>0.,"undefined_covariance")
    return (100.*np.sqrt(out)).tolist()

def profiles(images,record,p0,blur0,observed,*,creases=False,steps=10):
    sc=unpack(record["table"])
    dy=record["desk"]["shift_y_px"]
    q=p0.copy()
    z=geometry(q,sc)[0][2]
    k=z/sc[-1][0]
    s=np.array([k,k,k/max(q[3:]),k,k,k,.26])
    origin=offsets(p0,sc)
    blur=float(blur0)
    def build(q,blur,i):
        radius=max(3.1,min(5.5,3.6*blur)) if i>1 else 5.75
        pts=samples(images,sc,q,dy,radius,8.,creases and i>=1)
        H,g,diag=normal_eq(pts,blur,max(.25,1.05*.72**i),record["polarity"])
        # Samples in a small strip share texture and blur. Do not give
        # individual pixels the weight of independent surface measurements.
        H*=.25
        g*=.25
        errors=[]
        for observation in observed:
            error,j=constraint(q,sc,observation)
            w=1./np.hypot(1.,error/2.5)
            H+=w*np.outer(j,j)
            g+=w*error*j
            errors.append(error)
        return H,g,dict(diag,residuals=errors)
    for i in range(steps):
        H,g,stats=build(q,blur,i)
        A=H*s[:,None]*s[None,:]
        damp=.025 if i<2 else .001
        reg=np.diag(np.maximum(.02,np.diag(A))*damp)
        step=-s*np.linalg.solve(A+reg,g*s)
        jac=np.concatenate([project_jacobian(q,*sc,e)[1] for e in (0,1)])
        drift=np.linalg.norm(jac@step[:6],axis=1).max()
        step/=max(1.,drift/1.2,abs(step[6])/.28)
        q+=step[:6]
        blur=float(np.clip(blur+step[6],.44,1.75))
        need(min(q[3:])>3. and q[5]<sc[1]-3. and np.isfinite(q).all(),"implausible_extent")
        if i>=5 and drift<.002 and abs(step[6])<.003:break
    H,g,stats=build(q,blur,steps+1)
    final=offsets(q,sc)
    moved=float(np.max(np.linalg.norm(final-origin,axis=1)))
    cond=float(np.linalg.cond(H*s[:,None]*s[None,:]))
    need(cond<1.e6 and moved<7.5,"unsupported_motion")
    need((final>=3.).all() and (final<=np.array(images[0].shape[::-1])-4.).all(),"clipped_image")
    return q,dict(stats,blur=blur,steps=i+1,drift=moved,condition=cond,last=float(drift),
                  converged=bool(drift<.10 and abs(step[6])<.05),
                  local_sigma_pct=fisher(H,q))

def study(images,q,c,record,*,include_edge=True):
    output={}
    p=np.array(record["start"],float)
    sc=unpack(record["table"])
    def add(name,u,blur,obs,seams,steps):
        try:
            cand,report=profiles(images,record,u,blur,obs,creases=seams,steps=steps)
            row=dict(q=cand.tolist(),report=report)
            try:row["proof"]=evidence(images,q,c,record,cand)
            except FAIL as err:row["proof_error"]=str(err) or type(err).__name__
            output[name]=row
            return cand,report["blur"]
        except FAIL as err:
            output[name]=dict(reason=str(err) or type(err).__name__)
            return u,blur
    base,blur=add("line",p,1.15,[],False,10)
    try:
        obs,rejected=observations(images,q,c,sc,base,record["sigma"],record["desk"])
        output.update(observed=obs,excluded=rejected)
    except FAIL as ex:
        output.update(excluded=str(ex))
        obs=[]
    if obs and include_edge:add("panels",base,blur,obs,False,7)
    add("creases",base,blur,obs,True,8)
    return output
