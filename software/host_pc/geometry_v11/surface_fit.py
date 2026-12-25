"""Self-contained single-exposure cuboid fit with no empty reference.

The two views share pose, size and optical spread. Each has independent
nuisance levels. Gradients are contracted with the measured face contrasts
before assembling the 7x7 information matrix.
"""
import numpy as np
import mixed_panel_v9 as mix
from rigid_kernels_v9 import project_jacobian
from visible_faces_v9 import panels
from . import cold_envelope as env,surface_alignment,surface_native,measure as m,reference
from .panels import need


def initialize(data,cam,*,align=True):
    images=data[:2]
    table,sd,n=env.seed.support(*data[2:],cam)
    sides=env.seed.pair_seed(images,*data[2:],table,sd)
    p,report=env.seed.dimensions(sides,table)
    need(report["rms_px"]<3.,"weak_tangents")
    desk=dict(shift_y_px=0.)
    if align:
        table,desk=surface_alignment.align(data,table,p,sd)
        p,report=env.seed.dimensions(sides,table,desk["shift_y_px"])
        need(report["rms_px"]<3.,"weak_alignment")
    return table,sd,p,desk


def appearance(im,p,table,i,dy):
    o=mix.design(im,p,table,i,dy)
    o["faces"]=np.array(o["faces"])
    count=len(o["faces"])
    o["centre"]=np.r_[np.full(count,o["body"]-o["base"]),0.,0.]
    o["prior"]=np.diag(np.r_[np.full(count,1./64**2),np.full(2,1./12**2)])
    return o


def linearize(o,v,table,eye):
    uv,jac=project_jacobian(v[:6],*table,eye)
    ids=o["faces"]
    terms=surface_native.panel(o["pts"],uv[ids],v[6])
    F=terms[:,:,0].T
    body=F.sum(1)
    count=len(ids)
    need(body.max()<1.0001 and F.min()>-.0001,"folded_outline")
    # Schur elimination of one independent gain per face and two nuisance
    # shading slopes. Only intensity has a prior. No dimension is regularized.
    y=o["values"]
    pos=o["relative"]
    A=np.column_stack((F,body[:,None]*pos))
    vf=o["photosigma"]**2
    vb=o["background"]**2
    var=2.25+vf*body**2+vb*(1.-body)**2
    prior=o["prior"];mean=o["centre"]
    nu=5.
    weight=1./var
    beta=mean
    for _ in range(10):
        lhs=A.T*weight
        update=np.linalg.solve(lhs@A+prior,lhs@y+prior@mean)
        change=np.max(abs(update-beta))
        beta=update
        err=y-A@beta
        weight=(nu+1.)/(nu*var+err**2)
        if change<.004:break
    delta=beta-mean
    cost=float(.5*(np.sum(np.log(var)+(nu+1.)*np.log1p(err**2/(nu*var)))+delta@prior@delta))
    J=np.zeros((len(y),7))
    body_deriv=np.zeros_like(J)
    slope=pos@beta[count:]
    partial=np.empty_like(J)
    for k,face in enumerate(ids):
        partial[:,:6]=np.ascontiguousarray(terms[k,:,2:])@jac[face].reshape(8,6)
        partial[:,6]=terms[k,:,1]
        J+=partial*(beta[k]+slope)[:,None]
        body_deriv+=partial
    dispersion=body_deriv*((body*vf-(1.-body)*vb)/var)[:,None]
    lhs=A.T*weight
    link=np.linalg.solve(lhs@A+prior,lhs@J)
    projection=J-A@link
    info=(projection.T*weight)@projection+link.T@prior@link+2.*dispersion.T@dispersion
    gradient=dispersion.T@(1.-weight*err**2)-J.T@(weight*err)
    return cost,gradient,info,dict(levels=(beta[:count]+o["base"]).tolist(),points=len(y),
               mad=float(np.median(abs(err))),spread=float(np.max(abs(slope))))


def refine(images,table,initial,dy):
    obs=[appearance(im,initial,table,i,dy) for i,im in enumerate(images)]
    need((obs[0]["base"]-obs[0]["body"])*(obs[1]["base"]-obs[1]["body"])>0.,"polarity")
    mm=env.seed.geometry(initial,table)[0][2]/table[-1][0]
    factor=np.r_[mm,mm,mm/max(initial[3:]),mm,mm,mm,.25]
    first=np.r_[initial,1.]
    def system(v):
        need(.43<v[6]<1.95 and min(v[3:6])>3. and v[5]+3.<table[1] and np.isfinite(v).all(),
             "unbounded_shape")
        parts=[linearize(o,v,table,i) for i,o in enumerate(obs)]
        loss=sum(a[0] for a in parts)
        grad=sum(a[1] for a in parts)*factor
        info=sum(a[2] for a in parts)*np.outer(factor,factor)
        return loss,grad,info,[a[3] for a in parts]
    v=first
    val,g,H,out=system(v)
    baseline=val
    damp=.005;ended=False;gains=0
    for k in range(24):
        dp=-np.linalg.solve(H+damp*np.diag(np.maximum(.05,np.diag(H))),g)
        motion=float(np.max(abs(dp)))
        if motion<.002 and damp<.25:
            ended=True
            break
        next_v=v+factor*dp/max(1.,motion/1.5)
        try:loss,d,h,new=system(next_v)
        except m.NUMERIC:
            damp*=4.
            if damp>25.:break
            continue
        if loss>=val:
            damp*=4.
            if damp>25.:break
            continue
        gains+=1
        ended=(val-loss<.001 and motion<.02 and damp<.25)
        v,val,g,H,out=next_v,loss,d,h,new
        damp=max(.0001,damp/3.)
        if ended:break
    need(gains>0 and np.linalg.cond(H)<1.e8,"ambiguous_shape")
    drift=0.
    for i,o in enumerate(obs):
        new_uv,new_faces=panels(v[:6],*table,i)
        need(np.array_equal(o["faces"],new_faces),"switched_face")
        old=project_jacobian(initial,*table,i)[0]
        drift=max(drift,float(np.linalg.norm(old-new_uv,axis=1).max()))
        need(np.min(new_uv)>=5 and np.max(new_uv-images[0].shape[::-1])<-6,"clipped_stereo")
    need(drift<6.,"lost_outline")
    # Local sensitivity, not a calibrated uncertainty or a pass guarantee.
    sigma=np.sqrt(np.maximum(0,np.diag(np.linalg.inv(H))))*factor
    diag=dict(converged=ended,steps=k+1,improvement=baseline-val,blur=float(v[6]),
        drift=drift,eyes=out,local_pct=(100*sigma[3:6]/v[3:6]).tolist())
    return v[:6],diag


def compare(data,cam,initial,mode):
    table,sd,p,desk=initial
    dy=desk["shift_y_px"]
    if mode=="areas":
        v,details=refine(data[:2],table,p,dy)
    elif mode=="lines":
        from geometry_v10.profiled_panels import solve
        v,stats=solve(data[:2],dict(table=env.seed.scene_dict(table),sigma=sd,desk=desk),p,[])
        details=dict(converged=bool(stats["converged"]),steps=int(stats["steps"]),blur=stats["blur"])
    else:raise ValueError("unknown_surface_mode")
    b=reference.box(v,table,cam)
    return dict(env.prove(data,cam,b,table,sd,dy),details=details,desk=desk)
