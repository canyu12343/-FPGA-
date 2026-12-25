"""E95 identity for the SCCB release guard. Image geometry remains fixed."""
import hashlib,json
import numpy as np
from . import highlight,scene
from geometry_v10 import metric_scene_v10 as mg

VERSION="sccb_turnaround_v11"


def key(base,sources):
    text=json.dumps([VERSION,95,base["profile_sha256"],base["meter_sha256"],sources],sort_keys=True)
    h=hashlib.sha256(text.encode()).hexdigest()
    return h,int(h[:8],16)


def candidates(geom,q,conf):
    if geom.wire.epoch!=95:return highlight.candidates(geom,q,conf)
    active,supported=scene.foreground(q,conf)
    codes,stats=scene.admitted(np.where(active,q,np.uint16(0)))
    return codes,stats,supported


class FrameGeometry(highlight.FrameGeometry):
    def __init__(self,profile,parent,locator,base):
        super().__init__(parent,locator,base)
        sources=profile["bus_sources"]
        sha,code=key(parent,sources)
        mg.require(self.wire.epoch==94 and profile["epoch"]==95 and profile["bus_mode"]==VERSION
            and set(sources)=={"bus_stage.py","sccb_turnaround.py","i2c_master.v"}
            and all(profile[k]==parent[k] for k in ("params","mode","profile_sha256","swap","payload_sha256",
              "locator","locator_sources","locator_sha256","optical_mode","meter_sources","meter_sha256"))
            and not profile["measurement_verified"] and sha==profile["bus_sha256"]
            and profile["wire_id"]==profile["internal_id"]==code
            and code not in (0,0x09000001,0xfade0001,base["wire_id"],parent["wire_id"],locator["wire_id"])
            and profile["camera"]==dict(self.cam,cfg_epoch=95,calib_id=code),"wrong bus profile")
        self.cam=dict(profile["camera"])
        self.wire=mg.Profile(epoch=95,calib_id=code,swap=profile["swap"])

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
