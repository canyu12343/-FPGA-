"""Joint plane and uniform-face solver. Only measured Q6 and rectified images.

The desk is registered outside the object. Each top edge is then sought in
native pixels, testing its measured normal offset on each half in each eye.
No box size, distance, pose, color, filename or ground truth input.
"""
from workstation_depth_v9 import np,cv2
from scipy.special import ndtr
from stereo_support_v9 import localize
from tangent_cuboid_v9 import contours,dimensions
from panel_pose_v9 import fit
from facet_tilt_v9 import refine
from face_witness_v9 import line_pair,parallax,oriented_roof
from visible_faces_v9 import panels
from metrology_v9 import support_after_update
from contest_precision_v9 import FACTOR,budget
from udp_contest_v9 import reliable
from surface_sparse_v9 import valid_proof,locate
from panel_policy_v9 import pose,common_region
from plane_model_v7 import mad

METHOD="observed-facets-2"
TOP=((1,3),(3,7),(5,7),(1,5))
FAIL=(ValueError,np.linalg.LinAlgError,cv2.error,FloatingPointError)


def step_observation(y,s,t,sigma):
    """Fit a signed step independently of its intensity and tangential gradient."""
    if len(s)<22:raise ValueError("edge_support")
    inner=y[s>=2.*sigma]
    outer=y[s<=-2.*sigma]
    if min(len(inner),len(outer))<4:raise ValueError("edge_flank")
    # Start the amplitude and noise solely from opposing flanks.
    a,b=np.median(inner),np.median(outer)
    nt=max(1.5,float(mad(inner)))
    nb=max(1.5,float(mad(outer)))
    if abs(a-b)<max(9.,2.*np.hypot(nt,nb)):raise ValueError("edge_contrast")
    span=t.max()-t.min()
    if span<2:raise ValueError("edge_short")
    u=(t-t.mean())/span
    offset=0.
    beta=np.array([b,a-b,0.])
    for _ in range(10):
        z=(s-offset)/sigma
        alpha=ndtr(z)
        J=np.column_stack((np.ones(len(t)),alpha,u))
        w=1./(2.25+((1-alpha)*nb)**2+(alpha*nt)**2)
        err=y-J@beta
        w/=1.+w*err**2/6.25
        H=J.T@(w[:,None]*J)
        H[2,2]+=4./(nt**2+nb**2)
        beta=np.linalg.solve(H,J.T@(y*w))
        g=-beta[1]*np.exp(-.5*z*z)/(sigma*np.sqrt(2.*np.pi))
        orth=g-J@np.linalg.solve(H,J.T@(w*g))
        info=g@(w*orth)
        if info<5.:raise ValueError("weak_edge")
        delta=(y-J@beta)@(orth*w)/info
        if not np.isfinite(delta):raise ValueError("unstable_edge")
        offset+=np.clip(delta,-.5,.5)
        if abs(offset)>1.5:raise ValueError("edge_displaced")
        if abs(delta)<.001:break
    if (abs(offset)>.6 or abs(delta)>.04 or beta[1]/(a-b)<.65 or
            np.median(abs(y-J@beta))>.18*abs(beta[1])):raise ValueError("edge_model")
    return float(offset),float(info**-.5),float(beta[1])


def observe_edge(im,uv,edge,sigma):
    (p,r),normal=line_pair(uv,edge)
    span=np.linalg.norm(r-p)
    cut=3.5*sigma
    if span<2*cut+7:raise ValueError("short_edge")
    t=(r-p)/span
    pad=5*sigma+1.
    lo=np.maximum(0,np.floor(np.minimum(p,r)-pad).astype(int))
    hi=np.minimum(im.shape[::-1],np.ceil(np.maximum(p,r)+pad).astype(int)+1)
    y,x=np.mgrid[lo[1]:hi[1],lo[0]:hi[0]]
    u=(x-p[0])*t[0]+(y-p[1])*t[1]
    s=(x-p[0])*normal[0]+(y-p[1])*normal[1]
    ok=(u>cut)&(u<span-cut)&(abs(s)<=4.*sigma)
    out=[]
    for keep in (ok&(u<span/2),ok&(u>=span/2)):
        out.append(step_observation(im[y[keep],x[keep]].astype(float),s[keep],u[keep],sigma))
    if out[0][2]*out[1][2]<=0 or abs(out[0][0]-out[1][0])>.5:raise ValueError("broken_edge")
    return out


def binocular(images,q,scene,vertical,blur):
    eves=[]
    for eye,im in enumerate(images):
        uv,faces=panels(q,*scene,eye)
        uv+=np.r_[0.,eye*vertical]
        seen={}
        for edge in TOP:
            try:result=observe_edge(im,uv,edge,blur)
            except (ValueError,np.linalg.LinAlgError):continue
            name="-".join(map(str,edge))
            seen[name]=dict(interior=any(set(edge).issubset(poly) for poly in faces[1:]),samples=result)
        eves.append(seen)
    pair=[{},{}]
    for edge in sorted(set(eves[0])&set(eves[1])):
        left,right=[m[edge] for m in eves]
        if left["interior"]!=right["interior"]:continue
        if left["samples"][0][2]*right["samples"][0][2]<=0:continue
        for e in (0,1):pair[e][edge]=[x[0] for x in eves[e][edge]["samples"]]
    proof=parallax(q,scene,vertical,pair)
    # The same line must show the predicted parallax in both independent halves.
    # A false offset locked to the desk is not evidence for a roof.
    gaps=[]
    for m in proof["comparisons"]:
        name=m["edge"]
        per=[]
        for half,(_,_) in enumerate(m["error_px"]):
            per.append(float(np.hypot(*[a[name]["samples"][half][1] for a in eves])))
        gaps.append(min((abs(b)-abs(a))/max(u,.01) for (a,b),u in zip(m["error_px"],per)))
    if max(gaps)<3.:raise ValueError("edge_noise")
    return proof,eves,float(max(gaps))


def measure(images,q,c,cam,loc=None,*,trace=None):
    """A proposed estimate and evidence. A separate policy decides publication."""
    q=np.where(reliable(q,c),q,65535).astype("<u2")
    report=dict(method=METHOD,supported=False)
    try:
        if loc is None:loc=locate(q,c,cam,images)
        if not loc["found"] or not valid_proof(loc):raise ValueError("no_verified_location")
        scene,a,noise=localize(images,q,c,cam,loc)
        report["desk"]=a
        dy=a["shift_y_px"]
        if abs(dy)>=.5 or a["support"]<.7:raise ValueError("desk_alignment")
        edges=contours(images,q,c,scene,noise)
        start,init=dimensions(edges,scene,dy)
        seed,pre=fit(images,start,scene,dy)
        report["seed"]=seed.tolist()
        # The block jackknife and the linearized fit are estimated on the
        # registered support. The older Q6 plane's initial tilt correction
        # is not the remaining tilt uncertainty after alignment.
        prior=dict(shift_y_px=dy,movement_deg=a["last_update_deg"],sigma_angle_deg=a["sigma_angle_deg"])
        best,new,diag=refine(images,seed,scene,prior,pre)
        report.update(q=best.tolist(),normal=new[0].tolist(),distance_mm=float(new[1]),fit=diag,
                      prior=prior,initial_gains=pre["gains"])
        model=pose(report,cam)[1]
        report["overlap"]=common_region(loc,model,q.shape)
        report["observed"]=support_after_update(best,*new,q,6,c,noise)
        proof,flanks,snr=binocular(images,best,new,dy,diag["blur"])
        report.update(parallax=proof,flanks=flanks,edge_significance=snr)
        roof=oriented_roof(q,c,best,new,noise)
        report["roof"]=roof
        z=roof["median_mm"]
        scale=100*a["sigma_px"]*z/(cam["fx"]*cam["baseline_mm"])
        sigma=np.asarray(diag["conditional_sigma_pct"])
        stress=FACTOR*np.hypot(sigma,np.array([1.,1.,1.,3.])*scale)
        if not np.isfinite(stress).all() or stress.shape!=(4,):raise ValueError("invalid_sensitivity")
        report["stress"]=stress.tolist()
        if max(stress)>=budget(z):raise ValueError("sensitive_to_edges")
        if not np.isfinite(pre["gains"]+diag["gains"]).all() or min(pre["gains"]+diag["gains"])<=0:
            raise ValueError("weak_refinement")
        report["supported"]=True
    except FAIL as e:
        report["reject"]=str(e) or type(e).__name__
    return report

