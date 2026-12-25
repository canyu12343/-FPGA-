"""Visible cuboid edges in each rectified camera. No scoring labels at inference."""
import numpy as np
import cv2
from scipy.optimize import least_squares


def project_visible_edges(q, basis, n, b, camera, eye, fractions):
    x,y,theta,L,W,H=q
    fx,fy,cx,cy,B,dcx=camera
    co,si=np.cos(theta),np.sin(theta)
    axes=basis@np.array([[co,-si],[si,co]])
    center=basis@np.array([x,y])-b*n
    origin=np.array([eye*B,0.,0.])
    out=[]
    for i in range(2):
        for sign in (-1,1):
            side=center+sign*.5*q[3+i]*axes[:,i]
            top=sign*(origin-side)@axes[:,i] <= 0
            xyz=side+int(top)*H*n+fractions[:,None]*q[4-i]*axes[:,1-i]-origin
            uv=xyz[:,:2]/np.maximum(1.,xyz[:,2:])*[fx,fy]+[cx-eye*dcx,cy]
            out.append((eye,i,sign,int(top),uv))
    return out


def edge_samples(images, q, basis, n, b, camera):
    """Match samples along image normals. Keep physical IDs and independent eye evidence."""
    fr=np.linspace(-.40,.40,39)
    records=[]
    for eye,im in enumerate(images):
        h,w=im.shape
        for e,i,sign,top,uv in project_visible_edges(q,basis,n,b,camera,eye,fr):
            tangent=uv[-1]-uv[0]
            norm=np.linalg.norm(tangent)
            if norm<6: continue
            normal=np.array([-tangent[1],tangent[0]])/norm
            step=q.copy()
            step[3+i]+=2
            slot=2*i+int(sign>0)
            shifted=project_visible_edges(step,basis,n,b,camera,eye,fr)[slot][-1]
            jac=abs(np.median((shifted-uv)@normal))
            span=np.clip(jac*.03*q[3+i],1.2,4.)
            grid=np.linspace(-span,span,25)
            pts=uv[:,None]+grid[None,:,None]*normal
            def sample(points):
                return cv2.remap(im,points.astype('f'),None,cv2.INTER_LINEAR,borderMode=cv2.BORDER_REPLICATE)
            score=np.abs(sample(pts+.55*normal)-sample(pts-.55*normal))
            idx=(score*np.exp(-.5*(grid/span)**2)).argmax(1)
            chosen=pts[np.arange(len(fr)),idx]
            good=(score.max(1)>3)&(idx>0)&(idx<24)&(uv[:,0]>5)&(uv[:,0]<w-6)&(uv[:,1]>5)&(uv[:,1]<h-6)
            if good.sum()>=10:
                records.append((eye,slot,top,normal,chosen,good))
    return records,fr


def fit_cuboid_robust(images, q, basis, n, b, camera, top_heights):
    records,fr=edge_samples(images,q,basis,n,b,camera)
    if len({r[1] for r in records})<4:
        return q,dict(accepted=False,reason="insufficient_edges")
    train=np.arange(len(fr))%3!=1
    hs=top_heights[::max(1,len(top_heights)//120)]
    scale=max(1.,1.4826*np.median(abs(hs-np.median(hs))))
    def residual(x,fit):
        proj=[project_visible_edges(x,basis,n,b,camera,i,fr) for i in range(2)]
        errors=[]
        for eye,slot,top,normal,chosen,good in records:
            rec=proj[eye][slot]
            ids=good & (train if fit else ~train)
            delta=(rec[-1][ids]-chosen[ids])@normal
            errors.append(delta if rec[3]==top else np.full_like(delta,8.))
        errors.append((x[5]-(hs[::2] if fit else hs[1::2]))/scale)
        return np.concatenate(errors)
    tol=np.array([8,8,.035,.04*q[3],.04*q[4],max(.6,.02*q[5])])
    sol=least_squares(residual,q,args=(True,),bounds=(q-tol,q+tol),loss="huber",
                      f_scale=.45,x_scale="jac",max_nfev=12)
    before=np.mean(np.minimum(abs(residual(q,False)),2))
    after=np.mean(np.minimum(abs(residual(sol.x,False)),2))
    cov=np.linalg.pinv(sol.jac.T@sol.jac)*(2*sol.cost/max(1,len(sol.fun)-6))
    cond=np.linalg.cond(sol.jac*tol)
    ok=bool(sol.success and cond<500 and after<.94*before and not sol.active_mask.any())
    return (sol.x if ok else q),dict(accepted=ok,before=float(before),after=float(after),
        condition=float(cond),sigma=np.sqrt(np.maximum(0,cov.diagonal())).tolist(),edges=len(records))

