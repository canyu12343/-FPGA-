"""Two levels of depth evidence for a fixed, independently fitted outline.

The ordinary proof is unmodified. When low texture dominates the interior,
test two hardware-defined subsets and require distributed wall evidence
on the original, unfiltered raster. Never pick pixels by fit residual.
"""
import numpy as np
from . import bench_solid as bs,bench_witness,reference,solid_wall,table_native,measure as m
from .panels import need


def subset(data,bits):
    left,right,q,c=data
    need(bits in (0x40,0xc0),"confidence_kind")
    return left,right,q,np.where((c&bits)==bits,c,np.uint8(0))


def criteria(quality,refined,wall,spatial,total):
    # Both subsets must pass the full geometry test. In addition, demand
    # a supermajority on ZNCC curvature, and no isolated supporting stripe.
    return (quality["trusted"]>=96 and quality["cells"]>=4 and
        2*quality["agree"]>quality["trusted"] and
        refined["cells"]>=4 and refined["trusted"]>=48 and
        3*refined["agree"]>=2*refined["trusted"] and refined["median_px"]<.5 and
        spatial["occupied"]>=6 and min(spatial["rows"],spatial["cols"])>=2 and
        min(spatial["span"])>=22 and 4*total["agree"]>=total["trusted"] and
        solid_wall.accept(wall) and solid_wall.spread(wall))


def stratified(box,data,desk):
    # [6] is tex_ok, [7] is curv_ok. Neither bit implies valid disparity.
    # Both calls also check the native mask, range, and tile distribution.
    quality=table_native.witness(box,subset(data,0x40),desk.cam)
    refined=table_native.witness(box,subset(data,0xc0),desk.cam)
    x,y,a,g,lo,hi=bench_witness.samples(box,data,desk.table)
    agree=abs(a-g)<1.
    total=dict(trusted=len(x),agree=int(agree.sum()))
    mask=agree&((data[3][y,x]&0xc0)==0xc0)&(a>=.5*g)&(g>=2.*max(2./64.,desk.noise))
    need(mask.sum()>=24,"weak_refined_relief")
    x,y=x[mask]-lo[0],y[mask]-lo[1]
    width=int((hi[0]-lo[0]+10)//11)
    cells=np.flatnonzero(np.bincount(x//11+width*(y//11))>=3)
    spatial=dict(occupied=len(cells),rows=len(np.unique(cells//width)),cols=len(np.unique(cells%width)),
                 span=[int(np.ptp(x)),int(np.ptp(y))])
    wall=solid_wall.side(box,data,desk.table,desk.noise)
    need(criteria(quality,refined,wall,spatial,total),"depth_conflict")
    proof=dict(quality,basis="textured",refined=refined,spatial=spatial,raw=total)
    return proof,dict(wall,kind="wall")


def verify(box,data,desk):
    try:
        proof=table_native.witness(box,data,desk.cam)
    except m.NUMERIC as err:
        if str(err)!="depth_conflict":raise
        return stratified(box,data,desk)
    evidence=solid_wall.certify(box,data,desk.table,desk.noise)
    return dict(proof,basis="native"),evidence


def complete(desk,data,key,model,stats):
    need(stats["converged"],"did_not_converge")
    proof,wall=verify(model,data,desk)
    return dict(frame=key,empty=desk.origin,box=model,stats=stats,solid=wall,
                source_frame=key,depth_proof=proof,standalone=True,converged=True,
                inherited_dimensions=False,accuracy_verified=False,fit="outline",route="cold")


def measured(desk,data,key):
    prepared=bs.analysis(desk,data,"outline")
    initial,stats=bs.solve(data,prepared)
    model=reference.box(initial,desk.table,desk.cam)
    return complete(desk,data,key,model,stats)


def validated(proof,solid):
    if not isinstance(proof,dict) or not isinstance(solid,dict):return False
    try:
        if proof.get("basis","native")=="native":
            return proof["trusted"]>=24 and proof["cells"]>=4 and 2*proof["agree"]>proof["trusted"]
        return (proof["basis"]=="textured" and solid["kind"]=="wall" and
                criteria(proof,proof["refined"],solid,proof["spatial"],proof["raw"]))
    except (KeyError,ValueError,TypeError):return False
