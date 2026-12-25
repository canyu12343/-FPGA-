"""Refine the location proposal using sparse measured face disparities.

The working surface is a selection mask. No estimated dimension or
synthetic point is returned as a measured three-dimensional coordinate.
"""
from .local_preview import (np,cv2,need,crop_pair,paired,base,dimensions,visible_sample,
    guard,valid_proof,FAIL,scene_dict,reliable,check_planes,camera_ok,measured)
from area_center_v9 import visible
from rigid_stereo_fit_v9 import plane
from silhouette_seed_v10 import bounds,project_jacobian
from tangent_cuboid_v9 import supports

VERSION="OSC9-depth-preview-1"

def collect(q,c,scene,start,sigma):
    fx,fy,cx,cy,B,dc=scene[-1]
    x0,y0,x1,y1=bounds(project_jacobian(start,*scene,0)[0])
    h,w=q.shape
    need(0<=x0<x1<w and 0<=y0<y1<h,"clipped")
    step=max(1,int(np.sqrt((x1+1-x0)*(y1+1-y0)/2500)))
    y,x=np.mgrid[y0:y1+1:step,x0:x1+1:step]
    x=x.ravel()
    y=y.ravel()
    ok,z,face=visible(scene,start,x,y,0)
    code=q[y,x]
    d=code/64.-dc
    tol=max(.25,5.*sigma)
    valid=(ok & reliable(code,c[y,x]) & (d>fx*B/4500.) & (d<fx*B/135.) &
           (abs(fx*B/np.maximum(z,135.)-d)<tol))
    ids=np.flatnonzero(valid)
    xr=x[ids]-code[ids]/64.
    hit,rz,other=visible(scene,start,xr,y[ids],1)
    same=hit & (xr>=0.) & (xr<w) & (other==face[ids]) & (abs(fx*B/np.maximum(rz,135.)-d[ids])<tol)
    ids=ids[same]
    parts=[]
    for side in np.unique(face[ids]):
        k=ids[face[ids]==side]
        if len(k)<24:continue
        axis=int(side//2)
        try:plane(start,scene,axis)
        except FAIL:continue
        yb=(y[k]-y0)//6
        xb=(x[k]-x0)//6
        j,pop=np.unique(yb*((x1-x0)//6+1)+xb,return_inverse=True,return_counts=True)[1:]
        if len(pop)<3:continue
        r=np.column_stack(((x[k]-cx)/fx,(y[k]-cy)/fy,np.ones(len(k))))
        # A large correlation patch cannot contribute 121 independent samples.
        weight=np.minimum(1.,pop[j]*step*step/16.)/pop[j]
        parts.append((axis,r,d[k],weight))
    need(parts,"no_depth_planes")
    return parts

def joint(scene,start,edges,sigma,parts):
    dirs,_,bound=supports(edges,scene[-1],dy=0.,count=48)
    all_axes=np.arange(len(dirs))
    fb=scene[-1][0]*scene[-1][4]
    Z=(scene[2]@start[:2]+scene[0]*(start[5]/2.-scene[1]))[2]
    mm=Z/scene[-1][0]
    scale=mm*np.array([1.,1.,1./max(start[3:]),1.,1.,1.])
    noise=max(2./64.,sigma,.0015*fb/Z)
    def compute(p):
        J=[]
        e=[]
        w=[]
        for eye in (0,1):
            uv,j=project_jacobian(p,*scene,eye)
            dot=uv@dirs.T
            ids=np.argmin(dot,axis=0)
            g=dot[ids,all_axes]-bound[eye]
            J.append(np.einsum("ij,ijk->ik",dirs,j[ids])/.65)
            e.append(g/.65)
            w.append(np.full(len(dirs),.25))
        for axis,r,observed,weight in parts:
            a,der=plane(p,scene,axis)
            e.append((r@a-observed)/noise)
            J.append(r@der/noise)
            w.append(weight)
        x=np.concatenate(e)
        z=np.concatenate(w)
        row=np.vstack(J)*scale
        wt=z/np.sqrt(1.+x*x)
        return row.T@(wt[:,None]*row),row.T@(wt*x),float(z@np.sqrt(1.+x*x)),float(np.sqrt(np.mean(x[:96]**2))*.65)
    q=start.copy()
    H,g,loss,rms=compute(q)
    old=loss
    reg=np.diag([.12,.12,.18,.08,.08,.08])
    for i in range(4):
        delta=(q-start)/scale
        step=-np.linalg.solve(H+reg,g+reg@delta)
        if max(abs(step))<.005:break
        cand=q+scale*step/max(1.,max(abs(step))/1.25)
        if min(cand[3:])<=3. or cand[5]>=scene[1]-3.:break
        HH,gg,test,disp=compute(cand)
        if test>loss or disp>2.25:break
        q,H,g,loss,rms=cand,HH,gg,test,disp
    drift=max(np.linalg.norm(project_jacobian(start,*scene,e)[0]-project_jacobian(q,*scene,e)[0],
                             axis=1).max() for e in (0,1))
    need(drift<=4. and np.isfinite(q).all(),"moved_outside")
    return q,dict(faces=len(parts),noise_px=noise,steps=i+1,gain=float(old-loss),max_change_px=float(drift),rms_px=rms)

def candidates(location,images,q,c,cam):
    table,sigma=base(q,c,cam,(np.asarray(location["n"]),location["plane_d"],location["sigma"]))
    crops,d=crop_pair(images,q,c,table,sigma,location)
    failure="no_edges"
    for smooth in (1.25,2.25):
        try:
            edges=paired(crops,d,location["box"],smooth)
            pose,diag=dimensions(edges,table)
            need(diag["rms_px"]<=2.25,"wide_contour")
        except FAIL as exc:
            failure=str(exc)
            continue
        try:
            parts=collect(q,c,table,pose,sigma)
            new,report=joint(table,pose,edges,sigma,parts)
            yield new,dict(outline=diag,depth=report,blur=smooth)
        except FAIL as exc:failure=str(exc)
        if diag["rms_px"]<=1.5:
            yield pose,dict(outline=diag,blur=smooth)
    raise ValueError(failure)

def decide(location,images,q,c,cam):
    status=dict(method=VERSION,found=location["found"],field_verified=False)
    if not location["found"]:return dict(status,route="reject",reason=location["reason"])
    need(valid_proof(location),"invalid_prior")
    table,sd=base(q,c,cam,(np.asarray(location["n"]),location["plane_d"],location["sigma"]))
    veto=[]
    try:
        for pose,details in candidates(location,images,q,c,cam):
            try:
                p=visible_sample(q,c,table,pose,sd)
                model=dict(details,pose=pose.tolist(),table=scene_dict(table),sigma=sd)
                guard(location,p,model)
                if location["evidence"]=="two_eyes_q6_ring" and "depth" not in model:
                    need(abs(p["delta"])<=max(sd,.0625),"ring_disagreement")
                return dict(status,route="resampled",position=p,model=model)
            except FAIL as exc:veto.append(str(exc))
    except FAIL as exc:veto.append(str(exc))
    return dict(status,route="original",reason=veto[0] if veto else "unsupported",
                position={k:location[k] for k in ("box","u","v","xyz_mm")})

def locate(left,right,q,c,cam):
    camera_ok(cam)
    images=left,right
    check_planes(images,q,c)
    return decide(measured(q,c,cam,images),images,q,c,cam)
