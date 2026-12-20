"""OSC9. Only complete, camera-paired frames from the PG200 can reach a view."""
from dataclasses import dataclass
import struct,time,zlib
import numpy as np
if __package__:
    from .udp_depth_v9 import Profile as DepthProfile, Decoder as DepthDecoder, HEAD
else:
    from udp_depth_v9 import Profile as DepthProfile, Decoder as DepthDecoder, HEAD

SOURCE=("192.168.77.2",52010)
CERT=struct.Struct(">QiHHIIIIHHHHHHHHiiiI")
KEYS=("tick dt_cyc line_l line_r loc_ticks alert_ticks invalid excluded max_q max_x max_y status "
      "x0 y0 x1 y1 x_mm y_mm z_mm commit_ticks").split()
STRIDE=7
PIXELS=192
HEADER=HEAD.size+CERT.size
PACKET=HEADER+PIXELS*STRIDE
CLOCK=27_000_000
DTYPE=np.dtype([("raw_left","u1"),("raw_right","u1"),("left","u1"),("right","u1"),("disp_q","<u2"),("conf","u1")])
ZERO=b"\0"*CERT.size
assert HEADER==96 and PACKET==1440 and DTYPE.itemsize==STRIDE


@dataclass(frozen=True)
class Profile(DepthProfile):
    def __post_init__(self):
        super().__post_init__()
        if self.width*self.height%PIXELS:raise ValueError("incomplete OSC9 blocks")

    @property
    def count(self):return self.width*self.height//PIXELS


def reliable(q,conf):
    return (q>0)&(q<6144)&((conf&0x12)==2)


def certificate(raw,pixels,cal,skew):
    info=dict(zip(KEYS,CERT.unpack(raw)))
    left,right=info["line_l"],info["line_r"]
    dt=info["dt_cyc"]
    state=info["status"]
    if (min(left,right)<16 or abs(left-right)>4 or abs(dt)>min(left,right)
        or abs(skew)>1 or (skew and dt*skew<=0)):
        raise ValueError("phase")
    if (not 0<info["loc_ticks"]<=info["commit_ticks"] or
        not 0<info["alert_ticks"]<=info["commit_ticks"] or not state&0x8000):
        raise ValueError("timestamp")
    info.update(skew_lines=2*dt/(left+right),alert_ms=info["alert_ticks"]*1000/CLOCK,
                location_ms=info["loc_ticks"]*1000/CLOCK,commit_ms=info["commit_ticks"]*1000/CLOCK,
                global_alert=(state>>10)&3,sectors=[(state>>(2*i))&3 for i in range(5)],
                loc_ok=bool(state&0x4000),loc_error=bool(state&0x2000),found=bool(state&0x1000))
    if not cal and (state&0xfff!=0xfff or info["found"]):
        raise ValueError("no_metric_profile")
    if info["loc_ok"] and info["loc_error"]:
        raise ValueError("ccl_status")
    q=pixels["disp_q"]
    h,w=q.shape
    if info["found"]:
        if (not info["loc_ok"] or info["loc_error"] or not 0<=info["x0"]<=info["x1"]<w or
            not 0<=info["y0"]<=info["y1"]<h or info["z_mm"]<=0):
            raise ValueError("ccl_range")
    elif any(info[k] for k in ("x0","x1","y0","y1","x_mm","y_mm","z_mm")):
        raise ValueError("stale_ccl")
    if np.any((q>=6144)&(q!=65535)):raise ValueError("illegal_code")
    coded=(q>0)&(q<6144)
    trusted=coded&((pixels["conf"]&0x12)==2)
    if (q.size-np.count_nonzero(coded)!=info["invalid"] or q.size-np.count_nonzero(trusted)!=info["excluded"]):
        raise ValueError("point_count")
    filtered=np.where(trusted,q,np.uint16(0))
    j=int(np.argmax(filtered))
    if (int(filtered.ravel()[j]),j%w,j//w)!=(info["max_q"],info["max_x"],info["max_y"]):
        raise ValueError("nearest")
    return info


class Decoder(DepthDecoder):
    """An invalid or skipped frame interrupts all downstream temporal fusion."""
    def __init__(self,profile=Profile(),timeout=.145):
        if not isinstance(profile,Profile):raise ValueError("expected OSC9 profile")
        super().__init__(profile,timeout)
        self.last_stamp=None
        self.total=profile.count
        self.common=(b"OSC9",self.total,profile.width,profile.height,profile.calib_id,profile.epoch)
        self.tail=((profile.flags,6,7,2),(profile.flags|1,6,7,2))

    def expire(self,now):
        super().expire(now)
        if self.last is None:self.last_stamp=None

    def push(self,packet,addr,now=None):
        if now is None:now=time.perf_counter()
        self.expire(now)
        if addr!=SOURCE:
            self.counts["foreign"]+=1
            return
        if len(packet)!=PACKET:
            self._reject("size")
            return
        sig,seq,i,num,w,h,cal,epoch,skew,crc,flags,frac,stride,ver=HEAD.unpack_from(packet)
        p=self.profile
        end=i==self.total-1
        if (i>=self.total or (sig,num,w,h,cal,epoch)!=self.common or
            (flags,frac,stride,ver)!=self.tail[end]
            or abs(skew)>1 or (not end and (crc or packet[32:HEADER]!=ZERO))):
            self._reject("metadata")
            return
        if self.current!=seq:
            if self.last is not None:
                delta=(seq-self.last)&0xffffffff
                if not 0<delta<0x80000000:
                    self.counts["old"]+=1
                    return
                if delta!=1:
                    self.counts["missing"]+=delta-1
                    self.generation+=1
            if self.current is not None:self._reject("incomplete")
            self.current=self.last=seq
            self.t0=self.last_time=now
            self.skew=skew
            self.pieces=[None]*num
            self.remaining=num
            self.crc=None
            self.terminal=None
        if self.skew!=skew:
            self._reject("inconsistent")
            return
        data=packet[HEADER:]
        if self.pieces[i] is not None:
            if self.pieces[i]!=data or (end and (crc!=self.crc or packet[32:HEADER]!=self.terminal)):
                self._reject("conflict")
            else:self.counts["duplicate"]+=1
            return
        self.pieces[i]=data if isinstance(data,bytes) else bytes(data)
        self.remaining-=1
        if end:
            self.crc=crc
            self.terminal=bytes(packet[32:HEADER])
        if self.remaining:return
        blob=b"".join(self.pieces)
        self.pieces.clear()
        if zlib.crc32(blob)!=self.crc:
            self._reject("crc")
            return
        raw=np.frombuffer(blob,dtype=DTYPE).reshape(h,w)
        try:info=certificate(self.terminal,raw,cal,skew)
        except ValueError as err:
            self._reject(str(err))
            return
        if self.last_stamp is not None:
            dt=(info["tick"]-self.last_stamp)&0xffffffffffffffff
            if not 0<dt<1<<63:
                self._reject("time_order")
                return
            if dt>int(.090*CLOCK):
                self.generation+=1
                self.counts["capture_gap"]+=1
        self.last_stamp=info["tick"]
        self.current=None
        self.last_complete=seq
        self.counts["complete"]+=1
        return dict(frame_id=seq,cfg_epoch=epoch,calib_id=cal,dline=skew,flags=p.flags|1,frac=6,
                    width=w,height=h,generation=self.generation,crc32=self.crc,raw=blob,
                    seconds=now,certificate=info,**{k:raw[k] for k in DTYPE.names})
