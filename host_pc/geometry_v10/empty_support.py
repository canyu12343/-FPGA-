"""Recover a single supported cuboid seed on a fixed, empty-reference rig.

Metric results are for engineering review only. The inputs contain no object
identity, class, prescribed pose, range or size. Nothing here creates a dense
disparity, publishes a measurement or changes an existing camera profile.
"""
from silhouette_seed_v10 import (support,check_planes,dimensions,scene_dict,register,
                            reliable,need,FAIL,geometry,np,cv2,bounds)
from plane_model_v7 import mad

def match_blank(image,blank):
    """Robust gain, black level and translation over BOTH spatial dimensions."""
    h,w=image.shape
    need(blank.shape==image.shape and blank.dtype==np.float32 and
         np.isfinite(blank).all() and blank.min()>=0 and blank.max()<=255,"reference_format")
    # Restrict reference motion to a subpixel correction. No free object warp.
    stride=max(int((h*w/40000)**.5),2)
    yy,xx=np.mgrid[10:h-10:stride,10:w-10:stride].astype("f")
    gy,gx=[cv2.Sobel(blank,cv2.CV_32F,a,b,ksize=3,scale=.125) for a,b in ((0,1),(1,0))]
    target=image[10:h-10:stride,10:w-10:stride].astype(float)
    gain,offset,dx,dy=1.,0.,0.,0.
    ix=(xx>w*.5).astype(int)+2*(yy>h*.5).astype(int)
    good=(target>4)&(target<250)
    need(good.sum()>len(target.ravel())*.32,"dark_support")
    def sample(v):
        return cv2.remap(v,(xx+dx).astype("f"),(yy+dy).astype("f"),cv2.INTER_CUBIC).astype(float)
    for _ in range(8):
        b=sample(blank)
        err=target-b*gain-offset
        sigma=max(1.5,float(mad(err[good])))
        weights=good/np.maximum(1.,(err/(2.5*sigma))**2)
        J=np.stack([b,np.ones_like(b),sample(gx)*gain,sample(gy)*gain],-1).reshape(-1,4)
        jt=J.T*weights.ravel()
        step=np.linalg.solve(jt@J,jt@err.ravel())
        gain+=step[0];offset+=step[1]
        dx+=np.clip(step[2],-.35,.35)
        dy+=np.clip(step[3],-.35,.35)
        need(.60<gain<1.60 and abs(offset)<48 and max(abs(dx),abs(dy))<1.25,
             "reference_changed")
        if np.max(np.abs(step)*[100,1,10,10])<.025:break
    reg=cv2.warpAffine(blank,np.array([[1.,0.,dx],[0.,1.,dy]],"f"),(w,h),
        flags=cv2.INTER_CUBIC|cv2.WARP_INVERSE_MAP,borderMode=cv2.BORDER_REFLECT101)*np.float32(gain)+np.float32(offset)
    estimate=reg[10:h-10:stride,10:w-10:stride]
    err=target-estimate
    sigma=max(1.5,float(mad(err[good])))
    fits=good&(np.abs(err)<=3.*sigma)
    texture=float(mad(estimate[fits]))
    need(sigma<12. and texture>max(4.,1.75*sigma),"unregistered_desk")
    scores=[]
    for j in range(4):
        mask=(ix==j)&fits
        if mask.sum()<80:continue
        a,b=target[mask].astype(float),estimate[mask].astype(float)
        a-=a.mean();b-=b.mean()
        corr=float(a@b/max(np.linalg.norm(a)*np.linalg.norm(b),1.e-8))
        if corr>.60 and mask.sum()>.35*(ix==j).sum():scores.append(corr)
    need(len(scores)>=3,"reference_not_global")
    return reg,dict(gain=float(gain),bias=float(offset),dx=float(dx),dy=float(dy),
                  noise=sigma,correlation=float(np.median(scores)),corners=len(scores))

def shapes(image,background,noise):
    delta=cv2.GaussianBlur(image.astype("f")-background,(3,3),.55)
    mag=np.abs(delta)
    gate=max(4.5*noise,7.)
    hard=(mag>gate).astype("u1")
    hard[:4,:]=hard[-4:,:]=hard[:,:4]=hard[:,-4:]=0
    initial=cv2.morphologyEx(hard,cv2.MORPH_CLOSE,np.ones((3,3),"u1"))
    initial=cv2.morphologyEx(initial,cv2.MORPH_OPEN,np.ones((3,3),"u1"))
    qty,label,stats,centers=cv2.connectedComponentsWithStats(initial,8)
    found=[]
    for j in np.argsort(-stats[1:,4])[:12]+1:
        x,y,w,h,n=map(int,stats[j])
        if n<64 or min(w,h)<6 or n>image.size*.5:continue
        if min(x,y,image.shape[1]-x-w,image.shape[0]-y-h)<8:continue
        if n<.18*w*h:continue
        crop=np.s_[y:y+h,x:x+w]
        selected=(label[crop]==j)
        values=delta[crop][selected]
        sign=1 if np.median(values)>0 else -1
        if (sign*values>0).mean()<.65:continue
        # Subtracting the stationary backdrop makes texture as useful as a
        # bright surface. Radiance will subsequently be eliminated per face.
        inside=float(np.median(np.abs(values)))
        mask=(selected&(mag[crop]>max(.5*inside,gate))).astype("u1")
        mask=cv2.morphologyEx(np.pad(mask,2),cv2.MORPH_CLOSE,np.ones((3,3),"u1"))
        curves,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
        if not curves:continue
        contour=max(curves,key=cv2.contourArea)
        area=cv2.contourArea(contour)
        if area<.56*n or len(contour)<16:continue
        path=contour[:,0,:].astype(float)+[x-2,y-2]
        found.append(dict(path=path,area=area,center=centers[j],sign=sign,signal=inside))
    return found

def link(objects,q,c,table,noise):
    n,b,_,(fx,fy,cx,cy,B,dc)=table
    fb=fx*B
    matches=[]
    for left in objects[0]:
        a=left["path"]
        lo,top,hi,bottom=bounds(a)
        region=np.s_[top:bottom+1,lo:hi+1]
        h,w=bottom+1-top,hi+1-lo
        mask=np.zeros((h,w),"u1")
        cv2.fillPoly(mask,[np.rint(a-[lo,top]).astype("i")],1)
        ii,jj=np.nonzero(cv2.erode(mask,np.ones((5,5),"u1"),borderValue=0)&reliable(q[region],c[region]))
        if len(ii)<24:continue
        y,x=ii+top,jj+lo
        desk=-fb/b*(n[2]+n[0]*(x-cx)/fx+n[1]*(y-cy)/fy)
        obs=q[y,x]/64.-dc
        elevated=(obs>desk+max(noise*2.,1./64))&(obs>fb/5500)&(obs<fb/135)
        if elevated.sum()<max(8.,.04*len(ii)):continue
        disparity=float(np.median(obs[elevated]))+dc
        for right in objects[1]:
            dx,dy=left["center"]-right["center"]
            if right["sign"]!=left["sign"] or dx<=dc:continue
            if abs(dy)>max(3.,.08*h) or abs(disparity-dx)>max(4.,.22*disparity):continue
            if not .63<right["area"]/left["area"]<1.58:continue
            merit=float(elevated.sum()*min(left["signal"],right["signal"])/(1.+abs(dx-disparity)+abs(dy)))
            matches.append((merit,left,right))
    need(len(matches)>0,"no_supported_pair")
    matches.sort(key=lambda z:-z[0])
    if len(matches)>1:need(matches[1][0]<.7*matches[0][0],"ambiguous_pair")
    return matches[0][1:]

def seed(images,q,c,cam,reference):
    check_planes(images,q,c)
    need(len(reference)==2,"missing_reference")
    blank,quality=zip(*(match_blank(im,back) for im,back in zip(images,reference)))
    objects=[shapes(u,v,info["noise"]) for u,v,info in zip(images,blank,quality)]
    need(all(objects),"no_closed_foreground")
    table,sd,n=support(q,c,cam)
    paired=link(objects,q,c,table,sd)
    p0,entry=dimensions(paired,table)
    need(entry["rms_px"]<3.,"proposal_not_cuboid")
    fresh,desk=register(images,q,c,table,p0,sd)
    p,fit=dimensions(paired,fresh,desk["shift_y_px"])
    need(fit["rms_px"]<3.,"tangents_disagree")
    return dict(table=scene_dict(fresh),initial_table=scene_dict(table),start=p.tolist(),sigma=float(sd),
             raw=p0.tolist(),samples=int(n),fit=fit,desk=desk,reference=list(quality),
             polarity=paired[0]["sign"],boxes=[bounds(x["path"]).tolist() for x in paired]),blank
