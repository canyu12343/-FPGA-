"""E98 adds a measured-support bit. Previous flags can be recovered losslessly."""
import hashlib
import json
import numpy as np
from . import recovery_profile as earlier,scene
from geometry_v10 import metric_scene_v10 as mg

VERSION="axes_r4_q6_v11"
SOURCES={"axial_support_v11.v","contest_path_v9.v","portable_e98.py"}


def key(parent,sources):
    text=json.dumps([VERSION,98,parent["profile_sha256"],parent["resync_sha256"],sources],sort_keys=True)
    h=hashlib.sha256(text.encode()).hexdigest()
    return h,int(h[:8],16)


def candidates(geom,q,c):
    if geom.wire.epoch!=98:return earlier.candidates(geom,q,c)
    active,supported=scene.foreground(q,c)
    codes,stats=scene.admitted(np.where(active,q,np.uint16(0)))
    return codes,stats,supported


def original(q,c):
    return (c&254)|(q!=65535).astype("u1")


def reference(q,c):
    """Independent integer check for bring-up. No replacement disparity."""
    mg.require(q.shape==c.shape==(480,640) and q.dtype==np.uint16 and c.dtype==np.uint8,"wrong image")
    test=(q>0)&(q<6144)&(c&82==66)
    d=q.astype("i2")
    y,x=d.shape
    s=(slice(4,-4),slice(4,-4))
    mid=d[s]
    axes=np.zeros_like(mid,dtype="u1")
    for u,v in ((4,0),(0,4),(4,-4),(4,4)):
        a=(slice(4+v,y-4+v),slice(4+u,x-4+u))
        b=(slice(4-v,y-4-v),slice(4-u,x-4-u))
        l,r=d[a],d[b]
        axes+=test[a]&test[b]&(abs(l-mid)<=128)&(abs(r-mid)<=128)&(abs(l+r-mid*2)<=32)
    out=np.zeros_like(test)
    out[s]=test[s]&(axes>=2)
    return out


def verify_support(q,c):
    mg.require(not np.any((q>=6144)&(q!=65535)),"reserved code")
    mask=reference(q,c)
    mg.require(np.array_equal(mask,c&1),"axis flag mismatch")
    return int(mask.sum())


class FrameGeometry(earlier.FrameGeometry):
    def __init__(self,profile,parent,*older):
        super().__init__(parent,*older)
        sources=profile["support_sources"]
        digest,code=key(parent,sources)
        new=dict(parent,support_sources=sources,support_mode=VERSION,support_sha256=digest,
                 wire_id=code,internal_id=code,epoch=98,camera=dict(self.cam,cfg_epoch=98,calib_id=code))
        mg.require(self.wire.epoch==97 and profile==new and set(sources)==SOURCES and
            not profile["measurement_verified"] and
            code not in (0,0x09000001,0xfade0001,parent["wire_id"],*(p["wire_id"] for p in older)),
            "wrong support profile")
        self.cam=dict(profile["camera"])
        self.wire=mg.Profile(epoch=98,calib_id=code,swap=profile["swap"])

    def check(self,f):
        self.identity(f)
        n=verify_support(f["disp_q"],f["conf"])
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
        return dict(frame_id=f["frame_id"],tick=str(cert["tick"]),crc32=f["crc32"],support=n,
                    sectors=s,global_alert=severity,proposal=actual,alert_ms=cert["alert_ticks"]*1000./mg.CLOCK)
