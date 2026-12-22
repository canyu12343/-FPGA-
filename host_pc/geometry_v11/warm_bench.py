"""Current-exposure box measurements on an explicitly registered empty desk.

A successful cold reading is independent of whether texture can be tracked.
An optical warm start only proposes the pose of the next six-parameter fit.
A failed fit destroys the track. A subsequent cold fit cannot inherit its data.
"""
import time
import numpy as np
from udp_contest_v9 import CLOCK
from . import desk_sequence as seq,edge_motion,follow,measure as m,moving_fit,moving_panels
from .panels import need


def interval(old,now):
    need(follow.profile(old,now),"profile_change")
    gap=(now["id"]-old["id"])&0xffffffff
    ticks=(int(now["tick"])-int(old["tick"]))&0xffffffffffffffff
    need(0<gap<2**31 and .025*CLOCK*gap<ticks<.045*CLOCK*gap,"out_of_order")
    return gap,ticks


def checked(item,key,origin):
    from .bench_monitor import confirmed
    need(item["frame"]==key and item["empty"]==origin and item["depth_proof"]["cells"]>=4 and
         item["accuracy_verified"] is False and item["inherited_dimensions"] is False and
         item["box"] and confirmed(item["solid"]),"unverified_measurement")
    return item


class Motion(seq.Sequence):
    """Operate without a descriptor when it cannot be established at startup."""
    def __init__(self,desk,geom,f,result):
        self.desk=desk
        self.geom=geom
        data=desk.read(geom,f)
        key=m.identity(f)
        checked(result,key,desk.origin)
        need(result["stats"]["converged"] and result["standalone"],"invalid_seed")
        checks=desk.check(data)
        rec=dict(table=desk.model,reference=[dict(noise=k[3]) for k in checks],
                 desk=dict(shift_y_px=desk.y))
        obs=(result,(data,rec,tuple(k[0] for k in checks),dict(stats=result["stats"])))
        self.path=moving_fit.Track(geom,f,result["box"],"velocity",obs)
        self.views=moving_panels.Polish.fixed(obs,self.path.fixed,desk.cam)
        self.seed=key
        self.lost=False
        self.length=0
        self.descriptor_issue=""
        try:
            self.path.anchor=edge_motion.Anchor(self.path.box,desk.cam,data)
            self.path.mode="velocity_retry"
        except m.NUMERIC as exc:
            # Only this optional second pose initializer is unavailable.
            self.descriptor_issue=str(exc)[:72]

    def prepare(self,f):
        need(not self.lost,"lost")
        self.lost=True
        data=self.desk.read(self.geom,f)
        self.desk.check(data)
        track=self.path
        key=m.identity(f)
        gap,ticks=interval(track.last,key)
        age=(int(key["tick"])-int(self.seed["tick"]))&0xffffffffffffffff
        need(0<age<=50*CLOCK,"anchor_expired")
        if gap==1:
            item=track.update(f)
        else:
            # Worker scheduling can skip camera frames during a cold fit.
            # The capture stream itself must have remained continuous. No
            # velocity extrapolation or descriptor crossing a skipped frame.
            need(gap<=30 and ticks<=CLOCK and not track.failed,"new_anchor_required")
            pose=track.pose.copy()
            need(not pose[3:].any(),"pose_only")
            value,x=track.fit(data,pose,moving_fit.limit(track.frame,pose))
            item=dict(value,frame=key,source_frame=self.seed,route="pose_reset")
            track.pose=np.r_[x[:3],0.,0.,0.]
            track.previous=None
            track.stamp=None
            track.last=key
        need(item["frame"]==key and item["source_frame"]==self.seed and
             item["inherited_dimensions"] is item["accuracy_verified"] is False and
             item["depth_proof"]["cells"]>=4,"unverified_fit")
        return data,item


class Reader:
    """Single-consumer session. Dropped profiles require a new empty desk."""
    def __init__(self,desk,geom,method="rich"):
        need(method in moving_panels.METHODS or method=="raw","unknown_fit")
        need(desk.origin and desk.cam==m.camera(geom),"profile_change")
        self.desk=desk
        self.geom=geom
        self.method=method
        self.previous=desk.origin
        self.motion=None
        self.closed=False

    def read(self,f):
        start=time.perf_counter()
        track,self.motion=self.motion,None
        key=m.identity(f)
        reason=None
        need(not self.closed,"closed")
        origin=self.desk.origin
        if not follow.profile(origin,key):
            self.closed=True
            need(False,"profile_change")
        gap,_=interval(self.previous,key)
        self.previous=key
        self.desk.read(self.geom,f)
        def emit(item):
            return dict(checked(item,key,origin),gap=gap,
                ms=(time.perf_counter()-start)*1000.,retry_reason=reason)
        if track is not None:
            try:
                item=track.update(f,self.method)
                result=emit(item)
                self.motion=track
                return result
            except m.NUMERIC as exc:
                reason=str(exc)[:72]
        # The full optical segmentation always starts on this exposure.
        try:
            cold=seq.seed(self.desk,self.geom,f)
            checked(cold,key,origin)
        except m.NUMERIC as exc:
            return dict(frame=key,empty=origin,reason=str(exc)[:72],retry_reason=reason,
                        ms=1000.*(time.perf_counter()-start),gap=gap,box=None,route="cold",
                        inherited_dimensions=False,accuracy_verified=False)
        problem=""
        try:
            track=Motion(self.desk,self.geom,f,cold)
            problem=track.descriptor_issue
        except m.NUMERIC as exc:
            track=None
            problem=str(exc)[:72]
        out=emit(dict(cold,source_frame=key,route="cold",fit="outline",
                      auxiliary_issue=problem,armed=track is not None))
        self.motion=track
        return out
