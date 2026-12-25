"""Estimate six free pose/size coordinates and common blur on one exposure.

Pixels are evaluated jointly over nine-sample strips. The two nuisance
appearance models and their correlations are independent. No photometry
is used to generate disparities. This module emits a hypothesis only.
"""
import numpy as np
from geometry_v10 import profiled_panels as model
from . import line_native as native,surface_native as area
from .panels import need


def design(im,q,scene,eye,dy):
    obs=model.setup(im,q,scene,eye,dy)
    obs["faces"]=np.asarray(obs["faces"])
    obs["inputs"]=native.fixed(obs)
    return obs


def system(o,v,scene,eye):
    uv,J=model.project_jacobian(v[:6],*scene,eye)
    ids=o["faces"]
    terms=area.panel(o["pts"],uv[ids],v[6])
    d=np.empty((len(o["pts"]),len(ids),7))
    d[:,:,6]=terms[:,:,1].T
    for k,f in enumerate(ids):
        d[:,k,:6]=np.ascontiguousarray(terms[k,:,2:])@J[f].reshape(8,6)
    return native.normal(o,terms[:,:,0].T,d,o["inputs"])


def solve(images,scene,q0,dy,blur=1.):
    need(np.shape(q0)==(6,) and np.isfinite(q0).all() and min(q0[3:])>2.5 and
         len(images)==2 and abs(dy)<.75,"bad_line_input")
    obs=[design(img,q0,scene,i,dy) for i,img in enumerate(images)]
    need(obs[0]["contrast"]*obs[1]["contrast"]>0.,"opposite_polarity")
    mm=model.geometry(q0,scene)[0][2]/scene[-1][0]
    scale=np.r_[mm,mm,mm/max(q0[3:]),mm,mm,mm,.25]

    def objective(v):
        need(min(v[3:6])>2.5 and scene[1]>v[5]+3. and np.isfinite(v).all()
                and .43<v[6]<2.,"bad_shape")
        terms=[system(o,v,scene,i) for i,o in enumerate(obs)]
        for t in terms:
            for key in ("value","grad","info"):t[key]/=3.
            t["cluster"]/=9.
        a,b=terms
        return a["value"]+b["value"],a["grad"]+b["grad"],a["info"]+b["info"],terms

    v=np.r_[q0,blur]
    cost,g,H,last=objective(v)
    base=[o["value"] for o in last]
    lm=.01
    done=False
    gains=0
    for i in range(26):
        hs=H*scale[:,None]*scale
        step=-np.linalg.solve(hs+np.diag(lm*np.maximum(np.diag(hs),.05)),scale*g)
        jump=max(abs(step))
        if jump<.001 and lm<=.5:
            done=True
            break
        new=v+scale*step/max(1.,jump/1.25)
        try:val,u,h,extra=objective(new)
        except model.FAIL:
            lm*=5.
            continue
        if val>=cost:
            lm*=5.
            if lm>100:break
            continue
        gains+=1
        delta=cost-val
        v,cost,g,H,last=new,val,u,h,extra
        if lm<.5 and jump<.02 and delta<.001:
            done=True
            break
        lm=max(.0001,lm/3.)
    q=v[:6]
    drift=0.
    for e,o in enumerate(obs):
        uv,faces=model.panels(q,*scene,e)
        need(np.array_equal(faces,o["faces"]),"visibility_changed")
        start=model.project_jacobian(q0,*scene,e)[0]
        drift=max(drift,float(np.linalg.norm(uv-start,axis=1).max()))
        need((uv>=4.).all() and (uv<np.array(images[e].shape[::-1])-5.).all(),"clipped")
    need(drift<7. and gains>0,"unbounded_fit")
    stats={n:[o[n] for o in last] for n in ("levels","lines","seams","noise","change","contrast")}
    return q,dict(stats,steps=i+1,moved=drift,converged=done,accepted=gains,blur=float(v[6]),
               gains=[float(t-o["value"]) for t,o in zip(base,last)],
               sensitivity=model.sensitivity(last,q))
