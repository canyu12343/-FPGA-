"""One in-flight frozen stereo measurement. Never supplies live frames."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import time
import numpy as np
import cv2
from temporal_v7 import measurement_gate,fuse_depth
from empty_desk_v7 import fit_empty_desk,check_desk


@dataclass
class Snapshot:
    generation:int
    action:str
    frame:dict
    result:dict
    elapsed:float


def select_frames(history,action,now):
    if action not in {"desk","measure","static"}:raise ValueError("unknown_action")
    n=1 if action=="measure" else 8
    saved=list(history)[-n:]
    if len(saved)!=n:raise ValueError("need_complete_burst")
    if not 0<=now-saved[-1][0]<.65 or now-saved[0][0]>2.:
        raise ValueError("stale_burst")
    for (ta,a),(tb,b) in zip(saved,saved[1:]):
        if ((b["frame_id"]-a["frame_id"])&0xffffffff)!=1 or not 0<=tb-ta<.65:
            raise ValueError("nonconsecutive_burst")
        if (a["cfg_epoch"],a["flags"],a["frac"])!=(b["cfg_epoch"],b["flags"],b["frac"]):
            raise ValueError("configuration_changed")
    return tuple(item[1] for item in saved)


class SnapshotWorker:
    """The UI owns all state. A background task may only return a tagged result."""
    def __init__(self,intr,solver):
        self.intr=dict(intr)
        self.solver=solver
        self.pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix="PG200Measure")
        self.pending=None
        self.generation=0
        self.prior=None
        self.action=None

    def submit(self,history,action,now):
        if self.pending is not None:raise ValueError("measurement_busy")
        if action=="desk":self.prior=None
        elif self.prior is None:raise ValueError("empty_desk_required")
        burst=select_frames(history,action,now)
        self.action=action
        self.pending=self.pool.submit(self._solve,self.generation,burst,action,self.prior)

    def _solve(self,generation,burst,action,prior):
        start=time.monotonic()
        last=burst[-1]
        try:
            if action=="desk":
                p=fit_empty_desk([frame["disp_q"] for frame in burst],self.intr)
                out=dict(valid=True,plane=np.asarray(p,dtype=float).tolist())
            else:
                check_desk(prior,last["disp_q"],self.intr)
                if action=="static":
                    frames=np.asarray([[frame["left"],frame["right"]] for frame in burst])
                    (left,right),motion,q=fuse_depth(frames,[f["disp_q"] for f in burst],return_pair=True)
                else:
                    left,right,q=last["left"],last["right"],last["disp_q"]
                out=self.solver(left,right,q,prior=prior,**self.intr)
                out=measurement_gate(out,left.shape)
                if "valid" not in out:raise ValueError("malformed_measurement")
                if out.get("valid") and not bool(out.get("publishable",True)):
                    out=dict(valid=False,reject_reason="solver_veto")
                if out.get("valid"):
                    dims=[out.get(k,np.nan) for k in ("L_mm","W_mm","H_mm")]
                    if not np.all(np.isfinite(dims)) or min(dims)<=0:
                        out=dict(valid=False,reject_reason="invalid_dimensions")
                if action=="static":out.update(motion=motion,first_frame=burst[0]["frame_id"])
        except (ValueError,KeyError,IndexError,ArithmeticError,np.linalg.LinAlgError,cv2.error) as exc:
            out=dict(valid=False,reject_reason=str(exc) or type(exc).__name__)
        except Exception as exc:
            # Never present an earlier measurement on an unexpected solver failure.
            import traceback
            traceback.print_exc()
            out=dict(valid=False,reject_reason="solver_error_"+type(exc).__name__)
        return Snapshot(generation,action,last,out,time.monotonic()-start)

    def poll(self):
        if self.pending is None or not self.pending.done():return None
        f=self.pending
        self.pending=self.action=None
        if f.cancelled():return None
        snapshot=f.result()
        if snapshot.generation!=self.generation:return None
        if snapshot.action=="desk":
            self.prior=np.asarray(snapshot.result["plane"]) if snapshot.result["valid"] else None
        if snapshot.result.get("reject_reason")=="desk_moved_or_occluded":self.prior=None
        return snapshot

    def invalidate(self):
        self.generation+=1
        self.prior=None
        if self.pending is not None:self.pending.cancel()

    def close(self):
        self.invalidate()
        self.pool.shutdown(wait=True,cancel_futures=True)

