"""Optional OSC9 geometry observer, separate from the V9 session logger.

The receiver and calibration lock are from the signed station. At most one
immutable payload is in service. The caller supplies the latest receiver
snapshot on each poll. Completed events carry their own left image and full
key. There is no overlay to paste onto another image.
"""
import time
from collections import Counter
from contest_station_v9 import LiveSurface
from contest_record_v9 import sample_id
from foreground_bundle_v9 import original
from workstation_depth_v9 import STALE,np
from .fast_location import preview,need,VERSION

class PreviewLane:
    def __init__(self,lock,pool):
        need(lock is not None and lock.profile.calib_id>0,"calibration_required")
        lock.check()
        self.lock=lock
        self.binding=LiveSurface(lock,None)
        self.pool=pool
        self.epoch=None
        self.token=0
        self.busy=None
        self.last_submit=None
        self.last_seen=None
        self.last_done=None
        self.stats=Counter()
        self.closed=False

    def invalidate(self,epoch):
        self.token+=1
        self.epoch=epoch
        self.last_submit=self.last_seen=self.last_done=None

    def compute(self,key,sample):
        f=original(sample,sample["raw"])
        need(key[1]==sample_id(f),"changed_frame")
        a=tuple(np.ascontiguousarray(f[k]) for k in ("left","right","disp_q","conf"))
        for arr in a:arr.flags.writeable=False
        prior,p,ms=preview(*a,self.lock.cam)
        need(prior["found"]==p["found"] and p["method"]==VERSION and not p["field_verified"],
             "preview_authority")
        det=dict(method=VERSION,frame_key=key[1],receiver_epoch=key[0],found=p["found"],
                 route=p["route"],reason=p.get("reason"),compute_ms=ms,field_verified=False,
                 evidence=prior.get("evidence"),commit_ms=f["certificate"]["commit_ms"],
                 end_to_end_ms=None)
        if p["found"]:
            det.update(position={k:p["position"][k] for k in ("box","u","v","xyz_mm")},
                       initial={k:prior[k] for k in ("box","u","v","xyz_mm")})
        return a[0],det

    def finish(self,now,can_show):
        if self.busy is None:return None
        job,token,key,frame=self.busy
        if not job.done():return None
        self.busy=None
        image,result=job.result()
        if not can_show or token!=self.token or self.epoch!=key[0]:
            self.stats["cancelled"]+=1
            return None
        need(self.binding.key_for(self.epoch,frame)==key and result["frame_key"]==key[1],"key_mismatch")
        self.lock.check()
        stamp=frame["seconds"]
        if not 0.<=now-stamp<STALE or self.last_done is not None and stamp<=self.last_done:
            self.stats["expired"]+=1
            return None
        self.last_done=stamp
        self.stats["completed"]+=1
        self.stats[result["route"]]+=1
        return image,dict(result,last_packet_to_poll_ms=round((now-stamp)*1000.,3),stamp=stamp)

    def poll(self,epoch,frames,now=None):
        """Producer snapshots are ordered oldest to latest. Never queue a backlog."""
        need(not self.closed,"lane_closed")
        if now is None:now=time.perf_counter()
        if not frames:
            self.invalidate(epoch)
            self.finish(now,False)
            return None
        last=frames[-1]
        if epoch!=self.epoch:self.invalidate(epoch)
        if not 0<=now-last["seconds"]<STALE:
            self.invalidate(epoch)
            self.finish(now,False)
            return None
        try:
            need(all(t["generation"]==last["generation"] for t in frames),"mixed_generation")
            key=self.binding.key_for(epoch,last)
            if self.last_seen is not None:
                old,prev=self.last_seen
                if prev[1][0]!=key[1][0]:self.invalidate(epoch)
                else:need((old==last["seconds"] and prev==key) or
                          (old<last["seconds"] and prev!=key),"receiver_order")
            self.last_seen=last["seconds"],key
            done=self.finish(now,True)
            if not self.busy and key!=self.last_submit:
                # Retain only immutable bytes plus a copy of the receipt. Never
                # trust a shared, mutable ndarray with a now-unrelated frame key.
                item={k:v for k,v in last.items() if not isinstance(v,np.ndarray)}
                item.update(certificate=dict(last["certificate"]),raw=bytes(last["raw"]))
                future=self.pool.submit(self.compute,key,item)
                self.busy=future,self.token,key,item
                self.last_submit=key
                self.stats["submitted"]+=1
            return done
        except Exception:
            self.invalidate(epoch)
            raise

    def close(self):
        if self.closed:return
        self.closed=True
        self.invalidate(None)
        if self.busy:
            job=self.busy[0]
            try:
                if not job.cancel():job.result()
            finally:
                self.busy=None
                self.stats["cancelled"]+=1
