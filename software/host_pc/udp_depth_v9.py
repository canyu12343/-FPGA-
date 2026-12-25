"""OSV9 hardware depth receiver. No disk images or simulated substitutes.

27000000 Hz stereo pipeline, 256 measured tuples per datagram.
The final chunk is a committed-frame certificate. All 5-byte tuples are
covered by the end-to-end CRC32 including invalid disparity codes.
"""
from collections import Counter
from dataclasses import dataclass
import struct
import time
import zlib
import numpy as np

SOURCE=("192.168.77.2",52009)
HEAD=struct.Struct(">4sIHHHHIHhIBBBB")
PIXELS=256
DATA=1280
PACKET=HEAD.size+DATA
DTYPE=np.dtype([("left","u1"),("right","u1"),("q","<u2"),("conf","u1")])


@dataclass(frozen=True)
class Profile:
    width:int=640
    height:int=480
    calib_id:int=0
    epoch:int=1
    swap:bool=False

    def __post_init__(self):
        if (not 0<self.width<=1280 or not 0<self.height<=720 or self.width*self.height%PIXELS
                or not 0<=self.calib_id<=0xffffffff or not 0<self.epoch<=65535):
            raise ValueError("invalid profile")
    @property
    def count(self):return self.width*self.height//PIXELS

    @property
    def flags(self):return 12|(2 if self.calib_id else 0)|(16 if self.swap else 0)


class Decoder:
    """One in-flight frame per receiver. Never accept a suffix of a lost frame."""
    def __init__(self,profile=Profile(),timeout=.25):
        self.profile=profile
        if not .02<=timeout<=1.:raise ValueError("frame timeout")
        self.timeout=timeout
        self.counts=Counter()
        self.last=None
        self.generation=0
        self.current=None
        self.last_complete=None
        self.last_time=None

    def _reject(self,key):
        self.counts[key]+=1
        self.current=None
        self.generation+=1

    def expire(self,now):
        if self.current is not None and (now-self.t0>self.timeout or now<self.t0):
            self._reject("timeout")
        # A reset requires silence before a lower counter can be accepted.
        if self.last_time is not None and now-self.last_time>.65:
            self.last=None
            self.last_complete=None
            self.last_time=None
            self.current=None
            self.generation+=1
            self.counts["stale"]+=1

    def push(self,packet,addr,now=None):
        if now is None:now=time.monotonic()
        self.expire(now)
        if addr!=SOURCE:
            self.counts["foreign"]+=1
            return
        if len(packet)!=PACKET:
            self._reject("size")
            return
        sig,seq,i,num,w,h,cal,epoch,skew,crc,flags,frac,stride,ver=HEAD.unpack_from(packet)
        p=self.profile
        if (i>=p.count or (sig,num,w,h,cal,epoch,flags,frac,stride,ver)!=
             (b"OSV9",p.count,p.width,p.height,p.calib_id,p.epoch,p.flags|int(i==p.count-1),6,5,1)
             or abs(skew)>2 or (i!=p.count-1 and crc!=0)):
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
            self.pieces={}
            self.crc=None
        if skew!=self.skew:
            self._reject("inconsistent")
            return
        data=bytes(packet[HEAD.size:])
        if i in self.pieces:
            if self.pieces[i]!=data or (i==num-1 and self.crc!=crc):self._reject("conflict")
            else:self.counts["duplicate"]+=1
            return
        self.pieces[i]=data
        if i==num-1:self.crc=crc
        if len(self.pieces)!=num:return
        blob=b"".join(self.pieces[j] for j in range(num))
        if zlib.crc32(blob)!=self.crc:
            self._reject("crc")
            return
        raw=np.frombuffer(blob,dtype=DTYPE).reshape(h,w)
        if np.any((raw["q"]>=96*64)&(raw["q"]!=65535)):
            self._reject("illegal_code")
            return
        self.current=None
        self.last_complete=seq
        self.counts["complete"]+=1
        return dict(frame_id=seq,cfg_epoch=epoch,calib_id=cal,dline=skew,flags=flags,frac=6,
                    width=w,height=h,left=raw["left"],right=raw["right"],disp_q=raw["q"],conf=raw["conf"],
                    generation=self.generation,crc32=self.crc,raw=blob,seconds=now)

