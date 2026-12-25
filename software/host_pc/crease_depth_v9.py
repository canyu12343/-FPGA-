"""Development candidate for weakly textured, light cuboids.

Test real, trusted Q6 samples crossing two visible top/side junctions.
A rendered or extrapolated interior is never used as a measurement. The
projection predicts where lines should be; both raw images and Q6 are
tested there. This branch cannot publish a result to the live workstation.
"""
from workstation_depth_v9 import np,cv2
from panel_policy_v9 import pose,common_region
from camera_envelope_v9 import sensitivity
from surface_consensus_v9 import valid_proof
from tangent_cuboid_v9 import base
from optical_meter_v9 import binocular,METHOD
from face_witness_v9 import line_pair
from visible_faces_v9 import panels
from contest_precision_v9 import FACTOR,budget
from udp_contest_v9 import reliable
NAME="ridge-q6-1"
BLOCK=11  # full ZNCC width. Do not count individual pixels as independent votes.
FAIL=(ValueError,FloatingPointError,np.linalg.LinAlgError,cv2.error)


def require(cond,msg):
    if not cond:raise ValueError(msg)


def strips(q6,c,q,scene,edge,offsets,noise,sigma):
    """Median of each full line segment, excluding corners and untrusted fills.

    At a physical junction the top and the vertical face have the same
    depth. Sample the observed seam. Neither a well-textured backdrop nor
    the uniform, unreliable middle of the top supplies supporting pixels.
    """
    n,b,_,cam=scene
    fx,fy,cx,cy,B,dc=cam
    require(noise>0. and b>q[5]>0. and .46<sigma<1.60,"invalid_parameters")
    j,k=edge
    require(j in (1,3,5,7) and k in (1,3,5,7) and (j^k) in (2,4),"not_top")
    for eye in (0,1):
        uv,faces=panels(q,*scene,eye)
        require(any(set(edge).issubset(poly) for poly in faces[1:]),"occlusion_boundary")
        if eye==0:(p,r),normal=line_pair(uv,edge)
    length=float(np.linalg.norm(r-p))
    cut=max(6.,4.*sigma)
    sections=int((length-2.*cut)//BLOCK)
    require(sections>=2,"short_crease")
    unit=(r-p)/length
    lo=np.floor(np.minimum(p,r)).astype(int)-3
    hi=np.ceil(np.maximum(p,r)).astype(int)+4
    require(np.all(lo>=0) and np.all(hi<=q6.shape[::-1]),"truncated_crease")
    y,x=np.mgrid[lo[1]:hi[1],lo[0]:hi[0]]
    t=(x-p[0])*unit[0]+(y-p[1])*unit[1]
    off=(x-p[0])*normal[0]+(y-p[1])*normal[1]
    delta=np.interp(t/length,[.25,.75],offsets)
    req=(t>=cut)&(t<length-cut)&(abs(off-delta)<=1.)
    v=reliable(q6[y,x],c[y,x])&req
    t,x,y,off=t[v],x[v],y[v],(off-delta)[v]
    # The comparison uses the predicted depth *at the line*, not the
    # nearest background pixel. Account for cross-line sampling distance.
    sx,sy=x-off*normal[0],y-off*normal[1]
    pred=lambda u,v:-(n[0]*(u-cx)/fx+n[1]*(v-cy)/fy+n[2])*fx*B
    d0=pred(x,y)/b
    roof=pred(sx,sy)/(b-q[5])
    obs=q6[y,x].astype(float)/64.-dc
    tol=3.*np.sqrt(noise**2+(1./64.)**2)+abs(pred(x,y)/(b-q[5])-roof)
    index=((t-cut)*sections/(length-2.*cut)).astype(int)
    records=[]
    for block in range(sections):
        keep=index==block
        count=int(keep.sum())
        row=dict(n=count,good=False,flat=False)
        if count>=6:
            error=abs(obs[keep]-roof[keep])
            flat=abs(obs[keep]-d0[keep])
            clear=roof[keep]-d0[keep]>2.*tol[keep]
            positive=(error<=tol[keep])&clear&(flat>tol[keep])
            negative=(flat<=tol[keep])&clear&(error>tol[keep])
            row.update(residual_px=float(np.median(error)),floor_px=float(np.median(flat)),
                       agree=int(positive.sum()),reject=int(negative.sum()),
                       good=bool(positive.sum()*2>count),flat=bool(negative.sum()*2>count))
        records.append(row)
    good=[i for i,z in enumerate(records) if z["good"]]
    bad=sum(z["flat"] for z in records)
    observed=sum(z["n"]>=6 for z in records)
    visible=len(good)>=2 and min(good)<sections/2<=max(good)
    support=(visible and bad==0 and observed*2>=sections and len(good)*3>=2*observed)
    return dict(edge=f"{j}-{k}",length_px=length,axis=j^k,sections=records,verified=len(good),
                flat=bad,qualified=int(observed),support=bool(support))


def certify(images,q6,c,cam,loc,value):
    """Separate Q6 seam evidence from interior and calibration sensitivity."""
    out=dict(policy=NAME,conditional=False,with_camera_stress=False)
    try:
        require(value.get("method")==METHOD and ("reject" not in value and value.get("supported") or
            value.get("reject")=="weak_roof_evidence"),"not_a_two_eye_model")
        require(loc.get("found") and valid_proof(loc),"missing_location")
        require(q6.dtype=="<u2" and c.dtype=="u1" and q6.shape==c.shape and
                all(im.shape==q6.shape and im.dtype=="u1" for im in images),"bad_input")
        dims,model=pose(value,cam)
        out["overlap"]=common_region(loc,model,q6.shape)
        q=np.asarray(value["q"],float)
        scene,noise=base(q6,c,cam,(value["normal"],value["distance_mm"],loc["sigma"]))
        desk=value["desk"]
        fit=value["fit"]
        blur=fit["blur"]
        dy=desk["shift_y_px"]
        require(desk["support"]>=.7 and abs(dy)<.5 and min(fit["gains"]+value["initial_gains"])>0.,
                "weak_optical_support")
        require(0.<desk["sigma_px"] and 0.<desk["sigma_angle_deg"] and .46<blur<1.60,"invalid_uncertainty")
        test,flanks,snr=binocular(images,q,scene,dy,blur)
        require(snr>=3.0,"ambiguous_edges")
        out.update(parallax=test,significance=snr,strips=[])
        for p in test["comparisons"]:
            key=p["edge"]
            if not all(t[key]["interior"] for t in flanks):continue
            edge=tuple(map(int,key.split("-")))
            offsets=[s[0] for s in flanks[0][key]["samples"]]
            row=strips(q6,c,q,scene,edge,offsets,noise,blur)
            row["photo_error_px"]=[abs(e[0]) for e in p["error_px"]]
            row["photo_floor_px"]=[abs(e[1]) for e in p["error_px"]]
            out["strips"].append(row)
        require({s["axis"] for s in out["strips"]}=={2,4},"one_visible_seam")
        require(all(s["support"] for s in out["strips"]),"unconfirmed_disparity")
        require(all(max(s["photo_error_px"])<=.5 for s in out["strips"]),"poor_correspondence")
        z=model["xyz_mm"][2]
        scale=100.*desk["sigma_px"]*z/(cam["fx"]*cam["baseline_mm"])
        L,W,H=dims
        tilt=100.*np.radians(desk["sigma_angle_deg"])*np.r_[H/L,H/W,np.hypot(L,W)/H,np.hypot(L,W)/H]
        var=np.array(fit["conditional_sigma_pct"])
        require(var.shape==(4,) and np.all(var>0.),"singular_fit")
        stress=FACTOR*np.sqrt(var**2+np.array([1.,1.,1.,9.])*scale**2+tilt**2)
        s=sensitivity(model,cam)["worst_pct"]
        require(np.isfinite(stress).all() and np.isfinite(s).all(),"invalid_stress")
        out.update(dims=dims,stress=stress.tolist(),camera=s,limit=budget(z))
        require(float(max(stress))<budget(z),"sensitive_dimension")
        out.update(conditional=True,with_camera_stress=bool(np.max(stress+s)<budget(z)))
    except FAIL as e:out.update(reject=str(e) or type(e).__name__)
    return out

