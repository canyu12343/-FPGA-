"""Independent stereo envelope on an observed table. No blank image or shape prior.

All initialization uses the current pair. Unknown light levels on each side of
an edge are profiled out independently. Optical support alone is insufficient
to declare a solid. Each box is checked against the original Q6 rays.
"""
import numpy as np
import cv2
from scipy.special import ndtr
from udp_contest_v9 import reliable
import silhouette_seed_v10 as seed
import desk_registration_v9 as reg
from . import measure as m,reference,direct_box as db,table_native,bench_witness,bench_optics
from .silhouette import contour,equation
from .panels import need


# A common scale for every strip in one eye. Blur is measured on the
# current image. The latent bright and dark levels are local, not global.
X=np.arange(-6,7)
S=np.arange(-16,17)*.25
WIDTH=np.arange(5,17)*.125
T=ndtr((X[None,None,:]-S[None,:,None])/WIDTH[:,None,None])
T-=T.mean(2,keepdims=True)
N=np.linalg.norm(T,axis=2)
T0=np.ascontiguousarray((T/N[:,:,None]).reshape(-1,len(X)).T)
TAG="dual_envelope_v1"


def samples(uv):
    edges=contour(uv)
    a,b=uv[edges[:,0]],uv[edges[:,1]]
    d=b-a
    lengths=np.linalg.norm(d,axis=1)
    need(np.all(lengths>.1),"collapsed_rim")
    normals=d[:,::-1]*[-1.,1.]/lengths[:,None]
    count=np.clip(np.floor(lengths-3.),0.,60.).astype(int)
    ix=np.repeat(np.arange(len(edges)),count)
    need(len(ix)>=24,"short_rims")
    k=np.arange(len(ix))-np.repeat(count.cumsum()-count,count)
    t=1.5/lengths[ix]+(1.-3./lengths[ix])*(k+.5)/count[ix]
    center=a[ix]+d[ix]*t[:,None]
    pix=np.rint(center).astype("i")
    normal=normals[ix]
    axis=np.eye(2,dtype="i")[abs(normal).argmax(1)]
    scale=(axis*normal).sum(1)
    return edges,ix,center,pix,axis,normal,scale


def localize(im,uv,dy):
    offset=np.array([0.,dy])
    edges,ix,center,pix,axis,n,scale=samples(uv+offset)
    plane=pix[:,None]+axis[:,None]*X[:,None]
    x,y=plane.transpose(2,0,1)
    need(np.all(plane>=0) and x.max()<im.shape[1] and y.max()<im.shape[0],"clipped_rim")
    value=im[y,x].astype(float)
    value-=value.mean(1,keepdims=True)
    norm=np.maximum(1.,np.sum(value**2,1))
    curves=(value@T0).reshape(-1,len(WIDTH),len(S))
    # Compute residual energy for each step, marginalizing over
    # the independent unknown light levels on both sides of it.
    response=curves**2
    index=np.arange(len(value))
    best=response.reshape(len(value),-1).argmax(1)
    width,step=np.divmod(best,len(S))
    strength=np.sqrt(response[index,width,step])/N[width,step]
    coherence=response[index,width,step]/norm
    stable=(coherence>.78)&(strength>=8.)&(step>0)&(step<len(S)-1)
    need(stable.sum()>=18,"low_contrast")
    blur=float(np.median(WIDTH[width[stable]]*abs(scale[stable])))
    wi=np.argmin(abs(WIDTH[None,:]*abs(scale[:,None])-blur),axis=1)
    lines=response[index,wi]
    k=lines.argmax(1)
    prev=lines[index,np.maximum(k-1,0)]
    top=lines[index,k]
    after=lines[index,np.minimum(k+1,len(S)-1)]
    diff=(after-prev)*.125/np.maximum(1.e-8,2.*top-prev-after)
    shift=S[k]+diff
    rise=np.abs(curves[index,wi,k])/N[wi,k]
    gain=top/norm
    correction=((pix-center)*n).sum(1)+scale*shift
    good=(gain>.72)&(rise>=8.)&(k>0)&(k<len(S)-1)&(abs(correction)<3.5)
    # A whole edge has to be supported, not just a handful of well
    # textured corners. Saturate the reward for high optical contrast.
    use=np.bincount(ix[good],minlength=len(edges))
    need((use>=4).sum()>=4,"too_few_edges")
    w=good*np.minimum(1.,rise/28.)*gain/(.10+np.maximum(.0,1.-gain))
    point=pix+shift[:,None]*axis-offset
    return (point,edges[ix],w,ix),edges,blur


def polish(data,initial,cam,dy):
    frame=db.Frame(initial,cam)
    p=np.zeros(6)
    base=frame.project(p)
    reads=[localize(data[i],uv,i*dy) for i,uv in enumerate(base["uv"])]
    for step in range(14):
        state=frame.project(p) if step else base
        H=np.zeros((6,6));rhs=np.zeros(6);stats=[]
        for i,(read,outline,blur) in enumerate(reads):
            uv=state["uv"][i]
            need(not step or np.array_equal(outline,contour(uv)),"switched_outline")
            J,r,w,bins=equation(read,uv,state["d"][i])
            H+=J.T@(J*w[:,None])
            rhs+=J.T@(w*r)
            mask=(w>0)&(abs(r)<.85)
            stats.append(dict(edges=int((np.bincount(bins[mask])>=4).sum()),kept=float(mask.mean()),
                              n=int(mask.sum()),mad=float(np.median(abs(r[w>0]))),blur=blur))
        need(np.linalg.cond(H)<1.e7,"singular_rim")
        dp=np.linalg.solve(H,rhs)
        move=float(np.max(np.linalg.norm(state["d"]@dp,axis=2)))
        need(np.isfinite(move),"unstable_step")
        if move<.01:break
        need(step<13,"rim_not_converged")
        p+=dp/max(1.,move/1.5)
    need(np.max(np.linalg.norm(state["uv"]-base["uv"],axis=2))<5.,"runaway_fit")
    need(all(t["edges"]>=4 and t["kept"]>.48 and t["mad"]<.55 for t in stats),"weak_outline")
    b=m.geometry(state["dims"][[1,2,0]],state["points"],cam,state["center"],data[0].shape[::-1])
    return b,dict(eyes=stats,steps=step+1,final_px=move)


def initialize(data,cam,*,align=True):
    images=data[:2];q,c=data[2:]
    table,sd,n=seed.support(q,c,cam)
    sides=seed.pair_seed(images,q,c,table,sd)
    p,report=seed.dimensions(sides,table)
    need(report["rms_px"]<3.,"weak_tangents")
    dy=0.
    if align:
        table,detail=reg.register(images,q,c,table,p,sd)
        dy=detail["shift_y_px"]
        p,report=seed.dimensions(sides,table,dy)
        need(report["rms_px"]<3.,"weak_alignment")
    return table,sd,reference.box(p,table,cam),dy


def prove(data,cam,box,table,noise,dy):
    depth=table_native.witness(box,data,cam)
    relief=bench_witness.evidence(box,data,table,noise)
    decision="q6"
    if not bench_witness.accept(relief):
        detail=bench_optics.optical(data,box,table,noise,dy)
        need(bench_optics.accept(detail),"insufficient_relief")
        decision="optical"
        relief=detail
    return dict(box=box,depth_proof=depth,relief=relief,decision=decision,reason="envelope",
                engine=TAG,accuracy_verified=False,inherited_dimensions=False)


def evaluate(data,cam,seeded,mode):
    table,sd,initial,dy=seeded
    if mode=="seed":b,details=initial,{}
    elif mode=="profiles":b,details=polish(data,initial,cam,dy)
    else:
        need(mode in ("contours","both"),"unknown_mode")
        trial=db.solve(initial,cam,data,mode)
        b,details=trial["box"],trial["edges"]
    return dict(prove(data,cam,b,table,sd,dy),details=details)
