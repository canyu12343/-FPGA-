"""Fresh fixed-bench measurements, with pose prediction and independent Q6 verification."""
import time
from . import bench_solid,measure as m,moving_fit,moving_panels,solid_wall
from .panels import need


def evidence(box,data,desk):
    return solid_wall.certify(box,data,desk.table,desk.noise)


def seed(desk,geom,f,*,mode="outline"):
    """Keep the illumination fit of exactly this acquisition, with no image copy."""
    data=desk.read(geom,f)
    result=bench_solid.measure(desk,data,mode)
    proof=evidence(result["box"],data,desk)
    need(result["stats"]["converged"] and result["depth_proof"]["cells"]>=4
         and result["inherited_dimensions"] is result["accuracy_verified"] is False,"unverified_start")
    value=dict(result,standalone=True,converged=True,solid=proof,frame=m.identity(f),
               empty=desk.origin)
    return value


class Sequence:
    """The pose search cannot reuse an earlier emitted width, height or length."""
    def __init__(self,desk,geom,f,result):
        self.desk=desk
        self.geom=geom
        need(result["frame"]==m.identity(f) and result["empty"]==desk.origin,"wrong_start")
        data=desk.read(geom,f)
        checks=desk.check(data)
        background=tuple(item[0] for item in checks)
        rec=dict(table=desk.model,reference=[dict(noise=item[3]) for item in checks],
                 desk=dict(shift_y_px=desk.y))
        obs=(result,(data,rec,background,dict(stats=result["stats"])))
        self.path=moving_fit.Track(geom,f,result["box"],"velocity_retry",obs)
        self.views=moving_panels.Polish.fixed(obs,self.path.fixed,desk.cam)
        self.seed=result["frame"]
        self.length=0
        self.lost=False

    def prepare(self,f):
        need(not self.lost,"lost")
        self.lost=True
        data=self.desk.read(self.geom,f)
        self.desk.validated(*data[2:])
        item=self.path.update(f)
        need(item["frame"]==m.identity(f) and item["source_frame"]==self.seed and
             item["inherited_dimensions"] is item["accuracy_verified"] is False and
             item["depth_proof"]["cells"]>=4,"unverified_fit")
        return data,item

    def finish(self,data,item,method):
        raw=item if method=="raw" else self.views.improve(data,item,method)
        proof=evidence(raw["box"],data,self.desk)
        return dict(raw,frame=item["frame"],source_frame=self.seed,solid=proof,
                    empty=self.desk.origin,fit=method,route=item["route"])

    def update(self,f,method="spaced"):
        t=time.perf_counter()
        data,item=self.prepare(f)
        try:
            val=self.finish(data,item,method)
        except m.NUMERIC as exc:
            if method=="raw":raise
            val=dict(self.finish(data,item,"raw"),declined=str(exc)[:64])
        self.length+=1
        self.lost=False
        return dict(val,ms=1000.*(time.perf_counter()-t))
