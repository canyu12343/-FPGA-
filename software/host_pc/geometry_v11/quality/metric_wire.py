"""E99 only. Receive the actual points and check all fields before publication.

The 1,600th block retains its ordinary certificate. Hardware points and tuples
are assembled in the same temporal generation, including out-of-order blocks.
Every packet remains unmodified in the source buffer.
"""
from collections import deque
from pathlib import Path
import ctypes as c
import subprocess
import tempfile
import zlib
from geometry_v10 import metric_input_v10 as mi
from . import cloud_profile as xyz
import udp_contest_v9 as wire

SOURCE=Path(__file__).with_name("cloud_verify.cpp")
ROOT=SOURCE.parents[4]/".sim_out"/"v11"/"rx"
MODULE=ROOT/("xyz_"+mi.digest(SOURCE)[:20]+".dll")
STAMP=MODULE.with_suffix(".sha256")


def version():
    if not (MODULE.is_file() and STAMP.is_file() and MODULE.resolve()==MODULE and STAMP.resolve()==STAMP
            and STAMP.read_text("ascii").strip()==mi.digest(MODULE)):
        raise ValueError("build and verify XYZ8 reader first")
    return dict(reader=mi.digest(Path(__file__)),oracle=mi.digest(Path(xyz.__file__)),
                verifier=mi.digest(SOURCE),module=mi.digest(MODULE))


def library():
    version()
    lib=c.CDLL(str(MODULE))
    lib.xyz_span.argtypes=[c.c_void_p,c.c_uint,c.c_char_p,c.c_uint,c.c_double,c.c_double]
    lib.xyz_span.restype=c.c_uint
    lib.xyz_verify.argtypes=[c.c_char_p,c.c_uint,c.c_char_p,c.c_uint]+[c.c_uint]*4
    lib.xyz_verify.restype=c.c_int
    return lib


def build():
    ROOT.mkdir(exist_ok=True,parents=True)
    if not MODULE.exists():
        with tempfile.TemporaryDirectory(dir=ROOT) as td:
            target=Path(td)/MODULE.name
            subprocess.run([mi.COMPILER,"-std=c++17","-O3","-static","-shared","-Wall","-Wextra","-Werror",
                            "-Wl,--no-insert-timestamp",SOURCE,"-o",target],check=True,timeout=120)
            signature=mi.digest(target)
            target.rename(MODULE)
            with STAMP.open("x",encoding="ascii") as f:f.write(signature+"\n")
    library()
    return version()


class Decoder(mi.MetricDecoder):
    def __init__(self,cfg,grid,key):
        if not isinstance(cfg,xyz.CloudWire) or cfg.epoch!=99:
            raise ValueError("E99 camera binding required")
        super().__init__(cfg,grid,key)
        self.native=library()
        self.bank=self.owner=None

    def _reject(self,key):
        self.bank=self.owner=None
        super()._reject(key)

    def push(self,packet,addr,now=None):
        if len(packet)!=wire.PACKET or addr!=wire.SOURCE:
            return super().push(packet,addr,now)
        seq,i=wire.HEAD.unpack_from(packet)[1:3]
        side=None
        if i<1599:
            side=bytes(packet[32:96])
            packet=bytes(packet[:32])+wire.ZERO+bytes(packet[96:])
        previous=self.current
        complete,stamp=self.last_complete,self.last_stamp
        f=super().push(packet,addr,now)
        if f is None and self.current!=seq:
            return
        # A timeout or a new sequence cannot inherit points from the old frame.
        if previous!=seq or self.owner is None:
            self.owner=seq
            self.bank=[None]*1599
        if seq!=self.owner:
            raise ValueError("foreign XYZ8 frame")
        if side is not None:
            other=self.bank[i]
            if other is not None and other!=side:
                self.counts["duplicate"]-=1
                self._reject("cloud_conflict")
                return
            self.bank[i]=side
        if f is None:return
        if not all(self.bank):raise ValueError("missing XYZ8 span")
        received=b"".join(self.bank)
        self.bank=self.owner=None
        raw=f["raw"]
        count=self.native.xyz_verify(raw,len(raw),received,len(received),*self.profile.constants)
        if count<0:
            # The UDP body and the grid passed, but a side field was missing
            # or wrong. Invalidate the entire generation including its image.
            self.validated-=1
            self.counts["complete"]-=1
            self.last_complete,self.last_stamp=complete,stamp
            self._reject("cloud_mismatch")
            return
        f.update(xyz8=received,xyz_count=count,xyz_crc=zlib.crc32(received))
        return f


class Audit(Decoder):
    def __init__(self,*args):
        super().__init__(*args)
        self.fifo=deque(maxlen=10)

    def push(self,*args):
        before=self.t0 if self.current is not None else None
        f=super().push(*args)
        if f is not None:
            if before is not None:f["transport_ms"]=1000.*(f["seconds"]-before)
            self.fifo.append(f)
        return f


class Source(mi.MetricInput):
    def __init__(self,cfg,grid,key,*,tap=False):
        super().__init__(cfg,grid,key)
        self.dec=(Audit if tap else Decoder)(cfg,grid,key)

    def accept(self,n):
        if not 0<n<=mi.BATCH:raise ValueError("batch size")
        dec=self.dec
        raw=self.raw
        end=n*mi.STRIDE
        i=0
        while i<end:
            # Interior spans only. The native comparator needs the 32-byte
            # header including epoch, calibration, flags, skew and peer.
            if dec.current is not None and dec.remaining>1 and dec.terminal is None and dec.timeout<=.65:
                start=1600-dec.remaining
                if self._recent!=(dec.current,dec.skew):
                    self._recent=(dec.current,dec.skew)
                    self._expected=mi.HEAD.pack(b"OSC9",dec.current,0,1600,640,480,
                        self.spec.calib_id,self.epoch,dec.skew,0,self.spec.flags,6,7,2)
                cap=min((end-i)//mi.STRIDE,dec.remaining-1)
                size=dec.native.xyz_span(self.address+i,cap,self._expected,start,dec.t0,dec.timeout)
                if size and not any(dec.pieces[start:start+size]):
                    if dec.owner!=dec.current or any(dec.bank[start:start+size]):
                        raise ValueError("XYZ8 span ownership")
                    stop=i+size*mi.STRIDE
                    offsets=range(i,stop,mi.STRIDE)
                    dec.pieces[start:start+size]=[bytes(raw[j+112:j+mi.STRIDE]) for j in offsets]
                    dec.bank[start:start+size]=[bytes(raw[j+48:j+112]) for j in offsets]
                    dec.remaining-=size
                    self.fast_count+=size
                    i=stop
                    continue
            stamp,length,peer=mi.HEADER.unpack_from(raw,i)
            if length>1440:raise ValueError("oversized native packet")
            self.ingest(bytes(raw[i+16:i+16+length]),mi.SOURCE if peer==1 else None,stamp)
            i+=mi.STRIDE
