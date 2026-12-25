"""Stereo rim registration for a bounded, measured-only location preview.

Only a previously accepted Q6 foreground is eligible. The projected cuboid
is a mask. It cannot supply XYZ, detection, an inferred depth or dimensions.
The pose is diagnostic and the point estimator rechecks both eyes on RAW.
"""
from .local_preview import (np,cv2,need,crop_pair,paired,base,dimensions,visible_sample,
    guard,valid_proof,FAIL,scene_dict,reliable,check_planes,camera_ok,measured,guard_depth)
from silhouette_seed_v10 import box_iou,project_jacobian
from edge_profile_v10 import rims

VERSION="OSC9-RimLoc-1"

def gradients(image,uv,lines,sign,eye):
    """Fixed native image sections. Return oriented subpixel offsets, quality,
    vertex pairs and linear interpolation coefficients for normal velocity."""
    i,k=np.array([(i,k) for i,k,crease in lines if not crease],dtype=int).T
    vec=uv[k]-uv[i]
    size=np.linalg.norm(vec,axis=1)
    good=size>=6.
    i,k,size,vec=[v[good] for v in (i,k,size,vec)]
    need(len(i)>=3,"too_few_edges")
    unit=vec/size[:,None]
    inward=unit[:,::-1]*[-1.,1.]
    inward[(inward*(uv.mean(axis=0)-uv[i])).sum(1)<0]*=-1.
    counts=np.clip(np.ceil((size-4.)/4.).astype(int),2,32)
    idx=np.repeat(np.arange(len(i)),counts)
    s=(np.arange(len(idx))-(counts.cumsum()-counts)[idx]+.5)/counts[idx]
    trim=np.minimum(.23,3./size[idx])
    t=(trim+(1.-2.*trim)*s)[:,None]
    normal=inward[idx]
    src=uv[i[idx]]+t*vec[idx]
    offsets=np.arange(-6.,6.01,.5)
    pos=src[:,None]+offsets[None,:,None]*normal[:,None]
    safe=((pos>=0.) & (pos<[image.shape[1]-1,image.shape[0]-1])).all((1,2))
    Y=cv2.remap(image,pos.astype("f"),None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE).astype(float)
    # A symmetric derivative over 2 pixels suppresses Bayer noise. Short peaks
    # within the same spread coalesce. A distant second edge reduces support.
    a=sign*(Y[:,4:]-Y[:,:-4])
    y=(a[:,:-2]+2.*a[:,1:-1]+a[:,2:])*.25
    grid=offsets[3:-3]
    peak=np.argmax(y/(1.+(grid/3.)**2),axis=1)
    g=y[np.arange(len(y)),peak]
    distance=grid[None,:]-grid[peak,None]
    posw=np.maximum(0.,y-.08*g[:,None])/(1.+(distance/2.)**6)
    shift=(posw@grid)/np.maximum(posw.sum(1),1.e-6)
    net=sign*(Y[:,-4:].mean(1)-Y[:,:4].mean(1))
    alt=np.maximum(0.,np.where(abs(distance)>2.5,abs(y),0.).max(1))
    trust=np.minimum(1.,g/30.)**2/(1.+(alt/np.maximum(6.,g))**2)
    ok=safe&(g>=6.)&(net>=8.)&(abs(shift)<3.75)&(abs(grid[peak])<=3.5)
    need(ok.sum()>=6 and len(np.unique(idx[ok]))>=3,"weak_rim")
    return tuple(m[ok] for m in (i[idx]+8*eye,k[idx]+8*eye,t,normal,shift,trust,idx+8*eye))

def align(images,scene,pose,sign):
    points=[]
    origin=[]
    for e,im in enumerate(images):
        uv,j,lines=rims(pose,scene,e)
        origin.append(uv)
        points.append(gradients(im,uv,lines,sign,e))
    a,b,t,n,target,trust,edge=tuple(np.concatenate(v) for v in zip(*points))
    seed=np.vstack(origin)
    anchor=seed[a]*(1.-t)+seed[b]*t
    balance=trust/np.maximum(1.,np.bincount(edge)[edge]/8.)
    def residual(p):
        data=[project_jacobian(p,*scene,e) for e in (0,1)]
        xy=np.vstack((data[0][0],data[1][0]))
        deriv=np.vstack((data[0][1],data[1][1]))
        sample=xy[a]*(1.-t)+xy[b]*t
        velocity=deriv[a]*(1.-t[:,:,None])+deriv[b]*t[:,:,None]
        error=np.sum(n*(sample-anchor),axis=1)-target
        J=np.einsum("ab,abc->ac",n,velocity)
        return error,J,deriv,xy
    p=pose.copy()
    x,j,D,xy=residual(p)
    scale=1./np.sqrt(np.maximum((D*D).sum((0,1))/16.,1.e-10))
    old=np.median(abs(x))
    reg=.10
    for r in [1.5,.85,.5,.35]:
        d=j*scale
        w=balance/(1.+(x/r)**2)
        H=d.T@(w[:,None]*d)
        need(np.linalg.cond(H)<1.e5,"weak_rim_rank")
        delta=np.linalg.solve(H+np.eye(6)*reg,-d.T@(w*x)-reg*(p-pose)/scale)
        movement=np.linalg.norm(D@(scale*delta),axis=1).max()
        p+=scale*delta/max(1.,movement/1.5)
        need(min(p[3:])>3. and p[5]<scene[1]-3.,"small_rim")
        x,j,D,xy=residual(p)
        if movement<.01:break
    drift=np.linalg.norm(xy-seed,axis=1).max()
    accurate=(abs(x)<.65)
    edges=sum(np.bincount(edge[accurate])>=2)
    need(np.isfinite(p).all() and drift<5. and np.median(abs(x))<=min(.48,old+.01)
         and edges>=5 and all(np.count_nonzero(accurate&(edge//8==e))>=5 for e in (0,1)),
         "inconsistent_rim")
    return p,dict(points=len(x),confirmed=int(accurate.sum()),edges=int(edges),start=float(old),
                  median=float(np.median(abs(x))),drift=float(drift))

def estimates(location,images,q,c,cam):
    table,sigma=base(q,c,cam,(np.asarray(location["n"]),location["plane_d"],location["sigma"]))
    crops,d=crop_pair(images,q,c,table,sigma,location)
    failure="no_outline"
    for smooth in (1.25,2.25):
        try:
            edges=paired(crops,d,location["box"],smooth)
            pose,diag=dimensions(edges,table)
            need(diag["rms_px"]<=2.5,"wide_contour")
        except FAIL as exc:
            failure=str(exc)
            continue
        try:
            better,stats=align(images,table,pose,edges[0]["polarity"])
            yield table,sigma,better,dict(rim=stats,outline=diag,blur=smooth)
        except FAIL as exc:failure=str(exc)
        if diag["rms_px"]<=1.5:yield table,sigma,pose,dict(outline=diag,blur=smooth)
    raise ValueError(failure)

def refine(location,images,q,c,cam):
    status=dict(method=VERSION,found=location["found"],field_verified=False)
    if not location["found"]:return dict(status,route="reject",reason=location["reason"])
    need(valid_proof(location),"invalid_prior")
    veto=[]
    try:
        for table,sigma,pose,info in estimates(location,images,q,c,cam):
            try:
                point=visible_sample(q,c,table,pose,sigma)
                m=dict(info,pose=pose.tolist(),table=scene_dict(table),sigma=sigma)
                if "rim" in info and info["rim"]["median"]<.30 and info["rim"]["edges"]>=7:
                    need(box_iou(location["box"],point["box"])>=.60,"rim_changed_target")
                    need(.90<point["xyz_mm"][2]/location["xyz_mm"][2]<1.1,"depth_disagreement")
                else:guard(location,point,m)
                guard_depth(location,point,m)
                return dict(status,route="resampled",position=point,model=m)
            except FAIL as exc:veto.append(str(exc))
    except FAIL as exc:veto.append(str(exc))
    return dict(status,route="original",reason=veto[0] if veto else "unsupported",
                position={k:location[k] for k in ("box","u","v","xyz_mm")})

def locate(left,right,q,c,cam):
    pair=left,right
    camera_ok(cam)
    check_planes(pair,q,c)
    return refine(measured(q,c,cam,pair),pair,q,c,cam)
