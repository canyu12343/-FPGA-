"""Physical E99. Eight independently verifiable metric records per ordinary datagram.

Each record is big-endian [slot, confidence, x_q2, y_q2, z_q2].
The slot is 0..191. FF followed by seven zeroes means no usable pixel.
Never publish a vertex from a rejected frame or from a neighbouring epoch.
"""
from dataclasses import dataclass
import hashlib
import json
import numpy as np
import udp_contest_v9 as wire
from .. import support_profile as previous, scene
from geometry_v10 import metric_scene_v10 as mg

MODE="xyz8_q2_osc9_e99"
SOURCE={"portable_e99.py","xyz8_v12.v","cloud_profile.py"}
SIZE=1599*64
POINT=np.dtype([("slot","u1"),("conf","u1"),("x",">i2"),("y",">i2"),("z",">u2")])
PROBES=np.asarray([9,15,3,21])
ROWS=np.arange(1599*8,dtype=np.int32)
PROBE_INDEX=ROWS[:,None]*24+PROBES


def coefficients(cam):
    """The transmitted metric coordinates refer to this calibrated rectified camera."""
    f,b,cx,cy=(cam[k] for k in ("fx","baseline_mm","cx","cy"))
    mg.require(cam["d_cx"]==0. and f==cam["fy"] and 0.<cx<640. and 0.<cy<480.,"rectified camera")
    a,h,v,z=map(round,[65536.*b*k for k in (1.,cx,cy,f)])
    mg.require(0<a<2**22 and 0<z<2**31 and
               max(h,v,639*a-h,479*a-v)<(32767*128*256) and
               z<65535*128*256,"projection bounds")
    return a,h,v,z


def descriptor(parent,sources):
    numerators=coefficients(parent["camera"])
    token=json.dumps([99,MODE,parent["support_sha256"],sources,numerators],sort_keys=True)
    digest=hashlib.sha256(token.encode("ascii")).hexdigest()
    code=int(digest[:8],16)
    return dict(parent,epoch=99,cloud=MODE,cloud_sources=sources,cloud_sha256=digest,
                wire_id=code,internal_id=code,projection=list(numerators),
                camera=dict(parent["camera"],cfg_epoch=99,calib_id=code))


@dataclass(frozen=True)
class CloudWire(wire.Profile):
    constants: tuple=()

    def __post_init__(self):
        super().__post_init__()
        mg.require(self.epoch==99 and (self.width,self.height)==(640,480)
                   and len(self.constants)==4 and min(self.constants)>0,"metric wire profile")


def reference(q,c,coef):
    """Independent integer oracle. No fills, no use of surface or detection results."""
    mg.require(q.shape==c.shape==(480,640) and q.dtype==np.uint16 and c.dtype==np.uint8,"depth array")
    test=q.ravel()[PROBE_INDEX]
    flags=c.ravel()[PROBE_INDEX]
    legal=(test>=128)&(test<6144)&((flags&18)==2)
    priority=legal*(8+((flags&1)<<2)+(flags>>7)*2+((flags>>6)&1))
    pick=priority.argmax(1)
    use=legal[ROWS,pick]
    ordinal=ROWS[use]
    index=ordinals_to_pixels(ordinal,pick[use])
    codes=q.ravel()[index].astype(np.int64)
    a,h,v,z=coef
    y,x=np.divmod(index.astype(np.int64),640)

    def rounded(values):
        part=(abs(values)+128*codes)//(256*codes)
        return np.where(values<0,-part,part)

    out=np.zeros(len(ROWS),dtype=POINT)
    out["slot"]=255
    out["slot"][use]=index%192
    out["conf"][use]=c.ravel()[index]
    out["x"][use]=rounded(a*x-h)
    out["y"][use]=rounded(a*y-v)
    out["z"][use]=rounded(z)
    return out


def ordinals_to_pixels(ordinals,chosen):
    return ordinals*24+PROBES[chosen]


def validate(cloud,q,c,coefficients):
    mg.require(isinstance(cloud,bytes) and len(cloud)==SIZE,"incomplete XYZ8 payload")
    expected=reference(q,c,coefficients)
    mg.require(cloud==expected.tobytes(),"XYZ8 payload disagrees with bound Q6 frame")
    return int(np.count_nonzero(expected["slot"]!=255))


class Geometry(previous.FrameGeometry):
    def __init__(self,profile,parent,*older):
        super().__init__(parent,*older)
        sources=profile["cloud_sources"]
        mg.require(self.wire.epoch==98 and set(sources)==SOURCE and profile==descriptor(parent,sources)
                   and profile["wire_id"] not in (0,0x09000001,0xfade0001,parent["wire_id"],
                                                   *(r["wire_id"] for r in older)),"wrong cloud profile")
        self.cam=dict(profile["camera"])
        self.wire=CloudWire(epoch=99,calib_id=profile["wire_id"],swap=profile["swap"],
                            constants=coefficients(self.cam))

    def check(self,f):
        self.identity(f)
        cert=f["certificate"]
        q,c=f["disp_q"],f["conf"]
        support=previous.verify_support(q,c)
        points=validate(f["xyz8"],q,c,self.wire.constants)
        severity,levels=mg.sectors(q,c,self.p)
        mg.require(cert["sectors"]==levels and cert["global_alert"]==severity,"sector report")
        mg.require(0<cert["alert_ticks"]<=mg.CLOCK//20,"alert_late")
        mg.require(cert["loc_ok"] and not cert["loc_error"],"locator error")
        admitted,_=scene.admitted(np.where(scene.foreground(q,c)[0],q,np.uint16(0)))
        actual=mg.proposal(admitted,self.p)
        mg.require(cert["found"]==(actual is not None),"proposal presence")
        fields=("x0","y0","x1","y1","x_mm","y_mm","z_mm")
        mg.require(all(cert[k]==(actual[k] if actual else 0) for k in fields),"proposal geometry")
        return dict(frame_id=f["frame_id"],tick=str(cert["tick"]),crc32=f["crc32"],support=support,
                    points=points,sectors=levels,global_alert=severity,proposal=actual,
                    alert_ms=cert["alert_ticks"]*1000./mg.CLOCK)


class TrialDecoder(wire.Decoder):
    """Reference path for packet tests. Reject conflicting duplicates."""

    def __init__(self,profile):
        mg.require(isinstance(profile,CloudWire),"expected cloud")
        super().__init__(profile)
        self.owner=None
        self.bank=None

    def push(self,packet,addr,now=None):
        if len(packet)!=wire.PACKET or addr!=wire.SOURCE:
            return super().push(packet,addr,now)
        seq,i=wire.HEAD.unpack_from(packet)[1:3]
        side=None
        if i<self.total-1:
            side=bytes(packet[32:wire.HEADER])
            packet=bytes(packet[:32])+wire.ZERO+bytes(packet[wire.HEADER:])
        old=self.current
        row=super().push(packet,addr,now)
        if row is None and self.current!=seq:
            return
        if old!=seq:
            self.bank=[None]*(self.total-1)
            self.owner=seq
        mg.require(seq==self.owner,"cloud sequence")
        if side is not None:
            if self.bank[i] is not None and self.bank[i]!=side:
                self._reject("cloud_conflict")
                return
            self.bank[i]=side
        if row is None:
            return
        mg.require(all(self.bank),"incomplete cloud")
        blob=b"".join(self.bank)
        self.bank=self.owner=None
        validate(blob,row["disp_q"],row["conf"],self.profile.constants)
        row["xyz8"]=blob
        return row
