"""Secondary location on a *single* verified FPGA exposure.

Fit a supporting plane in Q6 coordinates. Either verify the dense residual
component against the raw binocular intensity pair, or try a weak relief
test on the same measurement. The output is a visible-surface sample, never
a shape, dimensions, model centre, projected centre or replacement depth.
"""
import numpy as np
from . import measure as m
from .panels import need
import surface_sparse_v9 as sparse
import surface_compete_v9 as compete
import surface_consensus_v9 as confirm
import surface_ops_v9


def prove(value,pair,q,c,cam):
    if not value:return
    need(sparse.valid_proof(value),"insufficient_evidence")
    v=confirm.confirm(value,q,c,cam,pair)
    if not v["found"]:return
    if compete.applies(v):
        t=compete.stripes(q,c,cam,v)
        if compete.unresolved(t):return
        v=dict(v,row_test=dict(stats=t,previous=list(map(int,v["box"])),picked="original"))
    need(compete.valid_proof(v),"invalid_proof")
    return v


def solve(data,cam,mode):
    pair=data[:2]
    q,c=data[2:]
    sparse.camera_ok(cam)
    if mode=="full":
        v=compete.locate(q,c,cam,pair)
        return v if v.get("found") and compete.valid_proof(v) else None
    need(mode in ("dominant","checked","local"),"unknown_mode")
    coeff=tuple(cam[k] for k in m.PARAMS)
    p,sigma,far,count,offset=sparse.table(q,c,coeff)
    common=dict(found=True,kind="visible_surface",support=count,n=(-p/np.linalg.norm(p)).tolist(),
                plane_d=offset,plane_disp=p.tolist(),sigma=sigma,
                kernel="win64" if surface_ops_v9.native() else "reference")
    raw=sparse.uv0(q,c,coeff,p,sigma,far,pair)
    if mode=="dominant":return dict(raw,evidence="raw_only") if raw else None
    best=sparse.check_component(q,c,pair,cam,coeff,p,sigma,dict(common,**raw)) if raw else None
    if best:return prove(best,pair,q,c,cam)
    if mode=="local":
        alt,_=sparse.weak(q,c,coeff,p,sigma,offset,pair)
        if alt:return prove(dict(common,evidence="two_eyes_q6_ring",**alt),pair,q,c,cam)


def position(data,cam,mode="checked"):
    try:
        v=solve(data,cam,mode)
        need(bool(v),"unconfirmed_desk")
        s=m.compact(dict(found=True,position=v,method=v["evidence"]))
        return dict(surface=s,reason=v["evidence"],plane=None,box=None)
    except m.NUMERIC as exc:
        return dict(surface=dict(found=False,reason=str(exc)),reason=str(exc),box=None,plane=None)
