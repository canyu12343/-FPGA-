"""E94 exposure-aware frame identity. The E93 connected-component algorithm is unchanged."""
import hashlib,json
import numpy as np
from . import scene
from geometry_v10 import metric_scene_v10 as mg

VERSION="material_highlights_v11"


def key(base,sources):
    text=json.dumps([VERSION,94,base["profile_sha256"],base["locator_sha256"],sources],sort_keys=True)
    h=hashlib.sha256(text.encode()).hexdigest()
    return h,int(h[:8],16)


def candidates(geom,q,conf):
    if geom.wire.epoch!=94:return scene.candidates(geom,q,conf)
    active,supported=scene.foreground(q,conf)
    codes,stats=scene.admitted(np.where(active,q,np.uint16(0)))
    return codes,stats,supported


class FrameGeometry(scene.FrameGeometry):
    def __init__(self,profile,parent,base):
        super().__init__(parent,base)
        sources=profile["meter_sources"]
        sha,code=key(parent,sources)
        mg.require(self.wire.epoch==93 and profile["epoch"]==94 and profile["optical_mode"]==VERSION
            and set(sources)=={"light_stage.py","highlight_v11.v","contest_path_v9.v"}
            and all(profile[k]==parent[k] for k in ("params","mode","profile_sha256","swap","payload_sha256",
                "locator","locator_sources","locator_sha256"))
            and not profile["measurement_verified"] and sha==profile["meter_sha256"]
            and profile["wire_id"]==profile["internal_id"]==code
            and code not in (0,0x09000001,0xfade0001,base["wire_id"],parent["wire_id"])
            and profile["camera"]==dict(self.cam,cfg_epoch=94,calib_id=code),"wrong highlight profile")
        self.cam=dict(profile["camera"])
        self.wire=mg.Profile(epoch=94,calib_id=code,swap=profile["swap"])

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
