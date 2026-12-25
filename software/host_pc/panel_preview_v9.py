"""On-demand common-face preview. Only the GUI owner can publish one result.
It cannot change the foreground export, the locator, or a fitted measurement.
"""
from dataclasses import dataclass
from foreground_bundle_v9 import original,validate_frame,verify_rows
from raw_surface_v9 import require,np,DT,NMIN
from udp_contest_v9 import reliable
from workstation_depth_v9 import cv2


def raster(frame,region,lock):
    lock.check()
    region.check(frame,lock.cam)
    p=lock.profile
    require((p.calib_id,p.epoch,p.flags|1)==(frame["calib_id"],frame["cfg_epoch"],frame["flags"]),"profile_change")
    validate_frame(frame,region.location,lock.cam)
    src=original(frame,frame["raw"])
    fields=("left","right","disp_q","conf")
    require(all(np.array_equal(src[k],frame[k]) for k in fields),"different_raster")
    verify_rows(src,region.location,lock.cam)
    return tuple(src[k] for k in fields)


def measured(a,images,cam):
    """Reject even one inserted, duplicated or moved point."""
    left,right,q,c=images
    require(a.dtype==DT and a.ndim==1 and not a.flags.writeable and len(a)>=NMIN,"bad_panel_points")
    u,v=a["u"].astype(int),a["v"].astype(int)
    require(u.max()<q.shape[1] and v.max()<q.shape[0] and
            (np.diff(v*q.shape[1]+u)>0).all(),"bad_panel_pixel")
    require(np.array_equal(q[v,u],a["q"]) and np.array_equal(c[v,u],a["conf"]) and
            np.array_equal(left[v,u],a["gray"]) and reliable(a["q"],a["conf"]).all(),"bad_panel_code")
    d=a["q"].astype(float)/64.-cam["d_cx"]
    require((d>0.).all() and (u>=a["q"]/64.).all(),"bad_panel_disparity")
    z=cam["fx"]*cam["baseline_mm"]/d
    xyz=np.column_stack(((u-cam["cx"])*z/cam["fx"],(v-cam["cy"])*z/cam["fy"],z))
    require(np.isfinite(xyz).all() and np.array_equal(xyz.astype("<f4"),a["xyz"]),"bad_panel_position")


@dataclass(frozen=True,eq=False)
class Preview:
    frame:dict
    region:object
    points:np.ndarray

    def select(self,frame,region,cam):
        require(self.frame is frame and self.region is region and not self.points.flags.writeable,
                "different_display_input")
        region.check(frame,cam)
        return self.points


def compute(frame,region,lock):
    from face_samples_v9 import foreground
    images=raster(frame,region,lock)
    a=foreground(images,dict(lock.cam),region.location)
    measured(a,images,lock.cam)
    region.check(frame,lock.cam)
    lock.check()
    return Preview(frame,region,a)


class PanelTask:
    def __init__(self):
        self.pending=None
        self.preview=None
        self.mode=None

    def clear(self):
        if self.pending is not None:self.pending[0].cancel()
        self.pending=self.preview=None
        self.mode=None

    def request(self,pool,frame,region,lock,mode=3):
        """Owner thread. Limit outstanding work to one active plus one queued."""
        require(mode in (3,4),"unknown_observation_request")
        self.clear()
        region.check(frame,lock.cam)
        if mode==4:
            from position_review_v9 import compute as work
        else:work=compute
        self.mode=mode
        self.pending=(pool.submit(work,frame,region,lock),frame,region,lock)

    def poll(self,frozen,lock):
        if self.pending is None:return None
        task,frame,region,cal=self.pending
        if (not frozen or frozen[0] is not frame or frozen[1] is not None or
                frozen[2] is not region or lock is not cal):
            self.clear()
            return None
        if not task.done():return None
        self.pending=None
        lock.check()
        try:
            result=task.result()
            result.select(frame,region,lock.cam)
            images=raster(frame,region,lock)
            if self.mode==3:
                require(isinstance(result,Preview),"different_analysis")
                measured(result.points,images,lock.cam)
            else:
                from position_review_v9 import SecondOpinion
                require(self.mode==4 and isinstance(result,SecondOpinion),"different_analysis")
        except (ValueError,cv2.error,ArithmeticError,np.linalg.LinAlgError):
            lock.check()
            return False
        self.preview=result
        return True

