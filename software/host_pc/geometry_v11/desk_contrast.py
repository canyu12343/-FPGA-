"""A terminal test of a *fixed* solid against three competing Q6 predictions.

Intended for broad near walls with unreliable texture, not small distant
images. No disparity is imputed, corrected, or sent back to the estimator.
A failed majority test is recorded as such even if spatial evidence exists.
"""
import numpy as np
from . import desk_confidence as dc,bench_witness,solid_wall,table_native,measure as m
from .panels import need


def compare(x,y,a,g,lo,hi):
    # Both alternatives are two one-pixel acceptance radii away.
    # Require enough geometric relief to distinguish them from the desk.
    informative=g>2.
    x,y,a,g=(v[informative] for v in (x,y,a,g))
    x=x-lo[0]
    y=y-lo[1]
    need(x.size>=96,"unresolved_height")
    width=int((hi[0]-lo[0]+10)//11)
    labels=(x//11)+(y//11)*width
    count=np.bincount(labels)
    occupied=count>=8
    need(occupied.sum()>=12,"few_apertures")
    def mean(vals):
        return np.bincount(labels,weights=vals)[occupied]/count[occupied]
    e=a-g
    good=abs(e)<1.
    win=mean(good)>.5
    supported=np.flatnonzero(occupied)[win]
    need(len(supported)>=6,"no_spatial_cluster")
    spans=[int(np.ptp(v)) for v in (supported%width,supported//width)]
    def affinity(z):return 1./(1.+z*z)
    score=affinity(e)
    tests=[]
    for other in (a,e-2.,e+2.):
        delta=mean(score-affinity(other))
        tests.append(dict(wins=int(np.sum(delta>0.)),gap=float(delta.mean()),
             scatter=float(delta.std(ddof=1)/np.sqrt(len(delta)))))
    blocks=x[good]*3//(hi[0]-lo[0])+3*(y[good]*3//(hi[1]-lo[1]))
    return dict(basis="contrast",trusted=len(x),agree=int(good.sum()),cells=len(np.unique(blocks)),
        median_px=float(np.median(abs(e))),bias_px=float(np.median(e)),windows=int(occupied.sum()),
        favored=int(win.sum()),span=spans,tests=tests)


def valid(proof,wall):
    """A separate basis. These votes are not a claim of iid significance."""
    try:
        count=proof["windows"]
        return (proof["basis"]=="contrast" and proof["native_pass"] is False and
            wall["kind"]=="wall" and solid_wall.accept(wall) and solid_wall.spread(wall) and
            proof["trusted"]>=96 and 5*proof["agree"]>=proof["trusted"] and proof["cells"]>=4 and
            abs(proof["bias_px"])<1. and count>=12 and proof["favored"]>=6 and
            len(proof["span"])==2 and min(proof["span"])>=2 and len(proof["tests"])==3 and
            all(2*t["wins"]>count and t["gap"]>2.*t["scatter"]>=0. for t in proof["tests"]))
    except (TypeError,ValueError,KeyError):return False


def competing(box,data,desk):
    wall=dict(solid_wall.side(box,data,desk.table,desk.noise),kind="wall")
    need(solid_wall.accept(wall) and solid_wall.spread(wall),"weak_wall")
    proof=compare(*bench_witness.samples(box,data,desk.table))
    proof.update(native_pass=False)
    need(valid(proof,wall),"weak_contrast")
    return proof,wall


def verify(box,data,desk):
    try:
        v=table_native.witness(box,data,desk.cam)
    except m.NUMERIC as exc:
        if str(exc)!="depth_conflict":raise
        try:return dc.stratified(box,data,desk)
        except m.NUMERIC:return competing(box,data,desk)
    return dict(v,basis="native"),solid_wall.certify(box,data,desk.table,desk.noise)


def validated(proof,wall):
    if not isinstance(proof,dict) or not isinstance(wall,dict):return False
    return valid(proof,wall) if proof.get("basis")=="contrast" else dc.validated(proof,wall)


def measure(desk,data,key):
    prepared=dc.bs.analysis(desk,data,"outline")
    solution,stats=dc.bs.solve(data,prepared)
    need(stats["converged"],"did_not_converge")
    model=dc.reference.box(solution,desk.table,desk.cam)
    proof,evidence=verify(model,data,desk)
    return dict(frame=key,empty=desk.origin,box=model,stats=stats,solid=evidence,
                source_frame=key,depth_proof=proof,standalone=True,converged=True,
                inherited_dimensions=False,accuracy_verified=False,fit="outline",route="cold")
