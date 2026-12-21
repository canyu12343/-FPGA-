"""Host reconstruction of the E93 hardware proposal. No filling or image-based depth."""
import hashlib, json
import numpy as np
import cv2
from geometry_v10 import metric_scene_v10 as mg
from .row_modes import signal,rr


def foreground(q,c):
    active,residue,spread,supported,_,_=signal(q,c)
    backed=active & supported & (residue>=384*np.maximum(spread,4))
    return np.where(supported,rr(backed),active & (c>=128)),int(supported.sum())


def admitted(q):
    mg.require(q.shape==(480,640) and q.dtype==np.uint16,"VGA Q6 required")
    fg=((q>=64)&(q<=6080)).astype("u1")
    n,index,stats,_=cv2.connectedComponentsWithStatsWithAlgorithm(fg,4,cv2.CV_32S,cv2.CCL_WU)
    x,y,w,h,a=stats.T
    accept=(x>158)&(x+w<=482)&(y>8)&(y+h<=471)&(w>=7)&(h>=7)&(a>=484)
    accept[0]=False
    return np.where(accept[index],q,np.uint16(0)),dict(
        components=n-1,fg=int(q.size-stats[0,4]),admissible=int(accept.sum()))


def candidates(geom,q,conf):
    if geom.wire.epoch==93:
        active,support=foreground(q,conf)
        cells,meta=admitted(np.where(active,q,np.uint16(0)))
    else:
        mg.require(geom.wire.epoch==92,"unsupported locator")
        active,support=mg.desk_strip_v10.foreground(q,conf)
        cells,meta=mg.workcell_v10.admitted(np.where(active,q,np.uint16(0)))
    return cells,meta,support


class FrameGeometry(mg.FrameGeometry):
    def __init__(self,profile,base):
        super().__init__(base)
        sources=profile["locator_sources"]
        tag=hashlib.sha256(json.dumps(["scene_v11",93,base["profile_sha256"],sources],
                                      sort_keys=True).encode()).hexdigest()
        code=int(tag[:8],16)
        mg.require(self.wire.epoch==92 and profile["locator"]=="scene_v11" and
            set(sources)==set(base["locator_sources"])|{"scene_stage.py","scene_gate_v11.v","rank_v11.v"} and
            all(sources[k]==v for k,v in base["locator_sources"].items()) and
            all(profile[k]==base[k] for k in ("params","mode","profile_sha256","swap","payload_sha256")) and
            code==profile["wire_id"]==profile["internal_id"] and code not in (0,0x09000001,0xfade0001,base["wire_id"]) and
            tag==profile["locator_sha256"] and profile["epoch"]==93 and
            profile["camera"]==dict(self.cam,cfg_epoch=93,calib_id=code),"locator identity")
        self.cam=dict(profile["camera"])
        self.wire=mg.Profile(epoch=93,calib_id=code,swap=profile["swap"])

    def check(self,f):
        self.identity(f)
        cert=f["certificate"]
        severity,s=mg.sectors(f["disp_q"],f["conf"],self.p)
        mg.require(cert["sectors"]==s and cert["global_alert"]==severity,"sector report")
        mg.require(0<cert["alert_ticks"]<=mg.CLOCK//20,"alert_late")
        mg.require(cert["loc_ok"] and not cert["loc_error"],"locator error")
        q,_,_=candidates(self,f["disp_q"],f["conf"])
        actual=mg.proposal(q,self.p)
        mg.require(cert["found"]==(actual is not None),"proposal presence")
        xyz=("x0","y0","x1","y1","x_mm","y_mm","z_mm")
        mg.require(all(cert[k]==(actual[k] if actual else 0) for k in xyz),"proposal geometry")
        return dict(frame_id=f["frame_id"],tick=str(cert["tick"]),crc32=f["crc32"],
                    sectors=s,global_alert=severity,proposal=actual,alert_ms=cert["alert_ticks"]*1000./mg.CLOCK)
