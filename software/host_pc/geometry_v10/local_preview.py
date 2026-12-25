"""Local, image-space refinement of an existing Q6 foreground, in worker context.

No floating-point disparity fitting. The two camera masks are proposed
in separately centred crops. A 3D tangent hull proposes face membership.
Per-pixel depth, final coordinates and all validity bits come from RAW.
"""
from .preview import (np, need, base, dimensions, bounds, box_iou, visible_sample,
                      scene_dict, valid_proof, measured, guard, camera_ok, check_planes, FAIL)
from silhouette_seed_v10 import candidates,cv2
from udp_contest_v9 import reliable

VERSION="OSC9-local-preview-1"

def crop_pair(images,q,c,table,sigma,loc):
    fx,fy,cx,cy,B,dc=table[-1]
    h,w=q.shape
    l,t,r,b=loc["box"]
    W,H=r-l+1,b-t+1
    pad=max(28,int(max(W,H)*.55))
    ref=fx*B/loc["xyz_mm"][2]+dc
    shift=int(round(ref))
    need(0<ref<128. and min(W,H)>=6 and min(l,t)>=0 and r<w and b<h,"invalid_detection")
    x0,x1=max(0,l-pad),min(w,r+1+pad)
    y0,y1=max(0,t-pad),min(h,b+1+pad)
    a,e=max(0,x0-shift),min(w,x1-shift)
    need(min(e-a,x1-x0,y1-y0)>12,"clipped")
    n,z=table[:2]
    s=max(1,int(np.sqrt((x1-x0)*(y1-y0)/2500)))
    yy,xx=np.mgrid[y0+1:y1-1:s,x0+1:x1-1:s]
    # Desk samples lie outside the proposed object and its matching radius.
    off=(xx<l-5)|(xx>r+5)|(yy<t-5)|(yy>b+5)
    code=q[yy,xx]
    flat=-fx*B/z*(n[2]+(xx-cx)*(n[0]/fx)+(yy-cy)*(n[1]/fy))
    ok=off & reliable(code,c[yy,xx]) & (flat>fx*B/9000.) & (abs(code/64.-dc-flat)<max(.12,4*sigma))
    xr=xx-np.rint(code/64.).astype(int)
    ok&=(xr>=a)&(xr<e)
    need(ok.sum()>=64,"sparse_desk")
    y=yy[ok]-y0
    rois=[(images[0][y0:y1,x0:x1],(y,xx[ok]-x0),np.array([x0,y0])),
          (images[1][y0:y1,a:e],(y,xr[ok]-a),np.array([a,y0]))]
    return rois,ref

def paired(rois,ref,box,smooth):
    options=[]
    for im,sites,offset in rois:
        eye=[]
        blur=cv2.GaussianBlur(im.astype('f'),(0,0),smooth)
        for sign in (1,-1):
            for obj in candidates(blur,sites,sign):
                path=obj["path"]+offset
                eye.append(dict(obj,path=path,center=obj["center"]+offset,box=bounds(path)))
        need(eye,"no_outline")
        options.append(eye)
    best=None
    for left in options[0]:
        overlap=box_iou(left["box"],box)
        if overlap<.40:continue
        for right in options[1]:
            if right["polarity"]!=left["polarity"]:continue
            a,b=left["center"]-right["center"]
            dif=abs(a-ref)
            ratio=left["area"]/right["area"]
            if not (.6<ratio<1.67 and a>0 and dif<max(4.,ref*.25) and abs(b)<max(3.,.08*(box[3]-box[1]))):
                continue
            merit=overlap*min(left["contrast"],right["contrast"])/(1.+.25*dif+.3*abs(b))
            if best is None or merit>best[0]:best=(merit,left,right)
    need(best is not None,"disjoint_hulls")
    return tuple(best[1:])

def fit(location,images,q,c,cam):
    table,sigma=base(q,c,cam,(np.asarray(location["n"]),location["plane_d"],location["sigma"]))
    crops,d=crop_pair(images,q,c,table,sigma,location)
    failure="no_outline"
    for smooth in (1.25,2.25):
        try:
            edges=paired(crops,d,location["box"],smooth)
            pose,diag=dimensions(edges,table)
            need(diag["rms_px"]<=1.5,"wide_contour")
            point=visible_sample(q,c,table,pose,sigma)
            model=dict(pose=pose.tolist(),table=scene_dict(table),sigma=sigma,blur=smooth,outline=diag)
            guard(location,point,model)
            return point,model
        except FAIL as exc:failure=str(exc) or type(exc).__name__
    raise ValueError(failure)

def guard_depth(prior,p,model):
    # A face proposal must agree with the native codes. Reject an unexplained
    # lateral crop larger than an 11x11 kernel on an existing binocular hull.
    need(abs(p["delta"])<=max(1./16.,model["sigma"]),"disparity_bias")
    if prior["evidence"]=="binocular_hull":
        a,b=np.asarray(prior["box"]),np.asarray(p["box"])
        need(max(abs(a-b))<=5 or box_iou(a,b)>=.8,"asymmetric_crop")

def refine(location,images,q,c,cam):
    status=dict(method=VERSION,found=location["found"],field_verified=False)
    if not location["found"]:return dict(status,route="reject",reason=location["reason"])
    need(valid_proof(location),"invalid_prior")
    try:
        p,model=fit(location,images,q,c,cam)
        guard_depth(location,p,model)
        return dict(status,route="resampled",position=p,model=model)
    except FAIL as exc:
        return dict(status,route="original",reason=str(exc) or type(exc).__name__,
                    position={k:location[k] for k in ("box","u","v","xyz_mm")})

def locate(left,right,q,c,cam):
    camera_ok(cam)
    images=left,right
    check_planes(images,q,c)
    loc=measured(q,c,cam,images)
    return refine(loc,images,q,c,cam)
