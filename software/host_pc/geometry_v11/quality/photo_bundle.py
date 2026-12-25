"""Local two-eye image alignment on FPGA-supported planes of a cuboid.

The decoder and the measured disparities never change. An image factor can
only constrain a plane at locations already selected by the native Q6 test.
Estimate a common residual of vertical alignment as a nuisance variable,
eliminating one horizontal shift for each occupied texture tile. No dimension
labels or background images enter here.
"""
from dataclasses import replace
import numpy as np
import cv2
from .. import measure
from ..panels import need
from ..joint import lines, bundle
from ..optics import projective as pg, adjust


def gradients(img):
    a=cv2.GaussianBlur(np.asarray(img,np.float32),(3,3),.6)
    return cv2.merge((a,cv2.Sobel(a,-1,1,0,scale=.125),cv2.Sobel(a,-1,0,1,scale=.125)))


def normalize(img,x,y):
    samples=cv2.remap(img,x.astype('f'),y.astype('f'),cv2.INTER_LINEAR)
    v=samples[:,:,0].astype(float)
    v-=v.mean(1,keepdims=True)
    sd=np.sqrt((v*v).mean(1)).clip(.5)
    return v/sd[:,None],samples[:,:,1:]/sd[:,None,None],sd


def fitting_step(error,model,jx,jy,mask):
    """Suppress local affine brightness and robustly pool vertical evidence."""
    def projected(g):
        return g-g.mean(1,keepdims=True)-model*(model*g).mean(1,keepdims=True)
    a,b=map(projected,(jx,jy))
    w=1./np.hypot(1.,error/.3)
    xx=(w*a*a).sum(1)+.08
    yy=(w*b*b).sum(1)
    xy=(w*a*b).sum(1)
    rx=(w*a*error).sum(1)
    ry=(w*b*error).sum(1)
    # Conditional information along the vertical direction after local dx.
    weight=np.maximum(0.,yy-xy*xy/xx)
    rhs=xy*rx/xx-ry
    accepted=mask&(weight>1.)
    prior=0.
    for _ in range(4):
        e=rhs-prior*weight
        robust=accepted/np.hypot(1.,e/(.12*weight+.08))
        prior=(robust@rhs)/(1.+robust@weight)
    dy=float(np.clip(prior,-.45,.45)) if accepted.sum()>=5 else 0.
    return np.clip(-(rx+xy*dy)/xx,-.45,.45),dy,xx,weight


def correlate(eyes,u,v,d,du,dv,*,iterations=4):
    """Evaluate two symmetric convolutions around the predicted image midpoint."""
    left,right=map(gradients,eyes)
    y,x=np.mgrid[-4:5,-4:5].reshape(2,-1)
    base=u-np.round(.5*d)
    mx,my=base[:,None]+x,v[:,None]+y
    x0=base-u
    inc=2.-du[:,None]
    offset=np.zeros(len(u))
    vertical=0.
    need(np.all(abs(du)<.5) and np.all(abs(dv)<1.),"view_grazing")
    for i in range(iterations+1):
        # disparity(u,v) is affine on each planar face. Right eye samples at y+vertical.
        gap=(d[:,None]+offset[:,None]+du[:,None]*(x0[:,None]+x)+dv[:,None]*(y-.5*vertical))/inc
        p,gl,sl=normalize(left,mx+gap,my-.5*vertical)
        q,gr,sr=normalize(right,mx-gap,my+.5*vertical)
        diff=q-p
        pair=gr+gl
        hx=-pair[:,:,0]/inc
        hy=(pair[:,:,1]-hx*dv[:,None])*.5
        good=(np.minimum(sl,sr)>=3.)&((p*q).mean(1)>.60)
        step,move,info,yinfo=fitting_step(diff,p,hx,hy,good)
        if i==iterations:break
        vertical=float(np.clip(vertical+move,-1.25,1.25))
        offset=np.clip(offset+step,-1.,1.)
    coherence=(p*q).mean(1)
    usable=good&(coherence>.85)&(info>2.5)&(abs(step)<.13)&(abs(offset)<.95)
    return offset,vertical,usable,coherence,info


def observe(data,pose,eyes):
    n=pose.axes
    p=pose.points()[data.index]
    fb=pose.cam["fx"]*pose.cam["baseline_mm"]
    distance=(n*p).sum(1)
    cam=pose.cam
    index=data.ray[:,3].astype(int)
    coef=(fb/distance[index])[:,None]*n[index]
    u=np.rint(data.ray[:,0]*cam["fx"]+cam["cx"])
    v=np.rint(data.ray[:,1]*cam["fy"]+cam["cy"])
    code=(data.ray[:,:3]*coef).sum(1)
    d=code+cam["d_cx"]
    du=coef[:,0]/cam["fx"]
    dv=coef[:,1]/cam["fy"]
    safe=(abs(du)<.5)&(abs(dv)<1.)&(u>=7)&(u<633)&(v>=7)&(v<473)&(u-d>=7)&(u-d<633)
    need(safe.any(),"no_projective_margin")
    result=correlate(eyes,u[safe],v[safe],d[safe],du[safe],dv[safe])
    delta,dy,good,corr,info=result
    residual=code[safe]+delta-data.code[safe]
    good &= abs(residual)<=.4
    valid=np.flatnonzero(safe)[good]
    diag=dict(used=len(valid),total=len(data.code),vertical=dy,
              ncc=float(np.median(corr[good])) if len(valid) else None,
              aligned=np.bincount(index[valid],minlength=3).tolist(),
              offset_px=float(np.median(residual[good])) if len(valid) else None)
    return valid,residual[good],diag


def refit(chart,eyes,q,stable,item,*,mode=lines.extract):
    cam=chart.cam
    model=np.asarray(item["corners"],float)
    seed=pg.Pose.read(model,cam)
    strokes=mode(eyes,model,cam,5.)
    support=bundle.quantized_observations(cam,model,q,stable)
    idx,error,diag=observe(support,seed,eyes)

    def solution(strength,level=.007):
        shift=np.zeros_like(support.code)
        shift[idx]=strength*error
        # One constraint per tile including its photometric correction.
        # No double counting of image and FPGA as two depth measurements.
        data=replace(support,code=support.code+shift)
        packet=adjust.Packet(strokes,data,chart,level)
        pose,info=packet.fit(seed)
        vertices=pose.points()
        result=measure.geometry(pose.side[[1,2,0]],vertices,cam)
        return dict(result,method=item["method"],photo=diag,native=float(np.median(abs(support.error(vertices,cam)))),
                    shape_change=info["change"],alpha=strength)
    return solution
