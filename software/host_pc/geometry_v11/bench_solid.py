"""Integrate both visible sides and a textured background in an empty-rig fit."""
import time
from geometry_v10 import desk_lines,empty_fit
from . import measure as m,bench_entry as entry,reference,table_native,radiometry as rad
from .panels import need

MODES=("outline","envelope","rays","panels")


def patches(data,checks,rec,p,scene):
    return [desk_lines.setup(a,k[0],p,scene,e,rec,"smooth")
            for e,(a,k) in enumerate(zip(data[:2],checks,strict=True))]


def analysis(setup,data,method):
    need(method in MODES,"unknown_fit")
    checks,match=entry.locate(setup,data)
    scene=setup.table
    rec=dict(table=setup.model,sigma=setup.noise,
        reference=[dict(noise=p[3]) for p in checks],
        desk=dict(shift_y_px=setup.y,sigma_px=setup.noise))
    sides=match if method=="outline" else [
        entry.desk_pose.section(a,b[0],entry.bounds(k["path"]),b[3])
        for a,b,k in zip(data[:2],checks,match,strict=True)]
    if method in ("rays","panels"):
        p=entry.combined(sides,setup,*data[2:])
    else:
        p,v=entry.dimensions(sides,scene,setup.y)
        need(v["rms_px"]<3.,"ambiguous_envelope")
    # Require a geometrically admissible start. No measured span appears
    # in the cost function or the initialization.
    reference.box(p,scene,setup.cam)
    obs=[]
    if method=="panels":
        obs,_=empty_fit.observations(data[:2],*data[2:],scene,p,setup.noise,rec["desk"])
    return checks,rec,p,scene,obs


def evaluate(o,v,sc,e):
    return o["native"].lines(v,sc,e)


def solve(data,job,*,native=True):
    checks,rec,p,scene,obs=job
    eyes=patches(data,checks,rec,p,scene)
    if native:
        for eye in eyes:eye.update(native=rad.Strips(eye))
    return desk_lines.optimize(p,scene,data[0].shape,eyes,obs,weight=4.,
                  evaluate=evaluate if native else desk_lines.lines)


def measure(setup,data,mode):
    job=analysis(setup,data,mode)
    p,stats=solve(data,job)
    need(stats["converged"],"did_not_converge")
    model=reference.box(p,setup.table,setup.cam)
    proof=table_native.witness(model,data,setup.cam)
    return dict(box=model,depth_proof=proof,accuracy_verified=False,inherited_dimensions=False,
                method=mode,stats=stats,initial=job[2].tolist(),solution=p.tolist(),
                registration=setup.optics)


def read(setup,geom,f,mode):
    t=time.perf_counter()
    value=measure(setup,setup.read(geom,f),mode)
    return dict(value,frame=m.identity(f),empty=setup.origin,ms=1000.*(time.perf_counter()-t))
