"""E99 target-surface position at the physical receiver boundary.

Never feeds metrology or alert decisions. A point from the CCL centroid
cannot be substituted for a metric sample. Discard candidates across outages.
"""
from collections import Counter, deque
import time
import zlib
from . import tracking, surface_slot, cargo_points, cargo_voter, patch_witness
from .. import measure


class Marker:
    def __init__(self):
        self.enabled=cargo_points.connect()
        self.guard=cargo_voter.Support()
        self.patch=patch_witness.Continuity()
        self.methods=Counter()
        self.times=deque(maxlen=18000)

    def reset(self):
        self.guard.reset()
        self.patch.reset()

    def select(self,f,meta,detection,data):
        # The highest priority is a point on a currently observed surface.
        # If a model exists but its check fails, do not nominate another object.
        result=surface_slot.current(f,meta,detection,data)
        if result.get("reason")!="no_current_surface":
            self.reset()
            return result
        return self.candidates(f["xyz8"],f["xyz_crc"],meta,data)

    def candidates(self,wire,crc,meta,data):
        frame=meta["frame"]
        if zlib.crc32(wire)!=crc:
            self.reset()
            return dict(available=False,reason="changed_cloud")
        args=frame["id"],frame["tick"],tracking.lineage(meta)
        cam=meta["cam"]
        reason="no_proposal"
        if self.enabled:
            try:
                raw=cargo_points.observe(data[2],data[3],wire,cam)
                gate=self.guard.witness(raw,data,cam,*args,kind=meta.get("capture_class",30))
            except measure.NUMERIC as exc:
                self.reset()
                return dict(available=False,reason=str(exc)[:72])
            if "conservative" in cargo_voter.release(gate):
                self.patch.reset()
                return dict(available=True,source="standing",record=gate["record"],token=frame.copy(),
                    cloud_crc=crc,component=gate["component"],edges=gate["edges"],
                    votes=gate["votes"],optical_votes=gate["optical_votes"])
            reason=gate["cause"] if not gate["available"] else "unconfirmed_foreground"
        current=None
        if meta.get("hw"):
            try:
                current=patch_witness.observe(data,cam,wire,meta["hw"])
            except measure.NUMERIC as exc:
                reason=str(exc)[:72]
        point=self.patch.update(current,*args,kind=meta.get("capture_class",30))
        if point:
            return dict(point,available=True,source="patch",token=frame.copy(),cloud_crc=crc)
        return dict(available=False,reason=reason if not current else "unconfirmed_patch")

    def update(self,f,meta,detection,data):
        t=time.perf_counter()
        r=self.select(f,meta,detection,data)
        dt=(time.perf_counter()-t)*1000.
        self.times.append(dt)
        self.methods[r.get("source",r.get("reason","unknown"))]+=1
        return dict(r,elapsed_ms=dt)

    def report(self):
        from .stream import quantiles
        return dict(enabled=self.enabled,counts=dict(self.methods),
                    stage_ms=quantiles(self.times),samples=len(self.times))
