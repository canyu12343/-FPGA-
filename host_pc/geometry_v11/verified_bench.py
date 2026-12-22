"""Automatic desk acquisition with explicit identity and per-reading checks."""
import time
from . import bench_continuity as bc,desk_contrast as vote,warm_bench as wb,measure as m
from .panels import need

MODES=("independent","guarded","spaced","rich")


class Session:
    """No pose is transmitted without a fresh, successful full optical fit."""
    def __init__(self,desk,geom,mode="guarded"):
        need(mode in MODES and desk.cam==m.camera(geom),"unknown_session")
        self.geom=geom
        self.desk=desk
        self.mode=mode
        self.motion=None
        self.origin=dict(desk.origin)
        self.association=bc.Confirm(desk.cam,desk.origin)
        self.key=desk.origin
        self.closed=False

    def measure(self,f):
        start=time.perf_counter()
        key=m.identity(f)
        track,self.motion=self.motion,None
        need(not self.closed,"closed")
        if not wb.follow.profile(key,self.origin) or self.origin!=self.desk.origin:
            self.closed=True
            need(False,"profile_change")
        gap,_=wb.interval(self.key,key)
        self.key=key
        data=self.desk.read(self.geom,f)
        why=None
        def emit(v):
            wb.checked(v,key,self.origin)
            need(vote.validated(v["depth_proof"],v["solid"]),"invalid_depth_basis")
            return dict(v,ms=(time.perf_counter()-start)*1000.,gap=gap,retry_reason=why)
        if track is not None:
            try:
                value=track.update(f,"spaced" if self.mode=="spaced" else "rich")
                # A disagreement about visible faces cannot certify a raw
                # contour. The independent fit starts again on this frame.
                if self.mode=="guarded":
                    need(value["fit"]!="raw",value.get("declined") or "missed_refinement")
                else:
                    need(value.get("declined")!="changed_visibility","changed_visibility")
                out=emit(value)
                self.motion=track
                return out
            except m.NUMERIC as exc:
                why=str(exc)[:72]
        try:
            cold=vote.measure(self.desk,data,key)
        except m.NUMERIC as exc:
            return dict(frame=key,empty=self.origin,box=None,reason=str(exc)[:72],route="rejected",
                retry_reason=why,ms=(time.perf_counter()-start)*1000.,gap=gap,
                inherited_dimensions=False,accuracy_verified=False)
        track=None
        aux=""
        if self.mode!="independent" and cold["depth_proof"]["basis"]=="native":
            try:
                track=wb.Motion(self.desk,self.geom,f,cold)
                aux=track.descriptor_issue
            except m.NUMERIC as exc:
                aux=str(exc)[:72]
        out=emit(dict(cold,armed=track is not None,auxiliary_issue=aux))
        self.motion=track
        return out

    def read(self,f):
        try:
            item=self.measure(f)
            return self.association.apply(item)
        except Exception:
            # A failed association must never be bridged by the next call.
            self.association.points=None
            self.motion=None
            raise
