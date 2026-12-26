"""E99 isolated reader. Keep both payloads under the same eight slot tickets.

The older readers and their archived verification digests are unchanged.
Each ticket reserves a 640x480x7 image and a side plane, which must both be
copied before acknowledgment. No point data is put in receipts or written
to disk.
"""
import ctypes as ct
import threading
import zlib
import hashlib
import struct
from contextlib import contextmanager
from pathlib import Path
from multiprocessing import get_context
from .. import isolated_input as old, grid_cache
from . import metric_wire as wire
from .cloud_profile import SIZE,CloudWire

TAG=struct.Struct("<QIIII")
AREA=old.NSLOT*old.SIZE
LENGTH=AREA+old.NSLOT*(SIZE+TAG.size)


def address(memory,slot):
    if not 0<=slot<old.NSLOT or ct.sizeof(memory)!=LENGTH:raise ValueError("XYZ8 slot")
    return ct.addressof(memory)+AREA+slot*(SIZE+TAG.size)


class Delivery(old.Delivery):
    def next(self,gen,f,counts):
        self.poll()
        if not self.free:
            self.total+=1
            self.relay_loss+=1
            return
        # Any subsequent acknowledgments append at the rear only. The
        # front slot cannot change until super().next() consumes it.
        points=f["xyz8"]
        if type(points) is not bytes or len(points)!=SIZE:raise ValueError("XYZ8 payload length")
        tag=TAG.pack(self.total+1,f["frame_id"],f["crc32"],f["xyz_count"],f["xyz_crc"])
        ptr=address(self.memory,self.free[0])
        ct.memmove(ptr,tag,TAG.size)
        ct.memmove(ptr+TAG.size,points,SIZE)
        super().next(gen,f,counts)


class Publisher(old.Publish,wire.Source):
    """Inherited publication and outage semantics with the E99 decoder."""


class Binding(old.Binding):
    """Validate the private copy before its image can enter the consumer ring."""
    def __init__(self,geom):
        super().__init__(geom)
        self.pending=None
        self.native=wire.library()
        self.constants=geom.wire.constants

    def identity(self,f):
        super().identity(f)
        token,tag,points=self.pending
        self.pending=None
        t,seq,crc,n,expected=tag
        if (token,f["frame_id"],f["crc32"])!=(t,seq,crc) or zlib.crc32(points)!=expected:
            raise ValueError("mispaired XYZ8 slot")
        raw=f["raw"]
        actual=self.native.xyz_verify(raw,len(raw),points,len(points),*self.constants)
        if actual<0 or actual!=n:raise ValueError("corrupt XYZ8")
        f.update(xyz8=points,xyz_count=n,xyz_crc=expected)


class View(old.View):
    def __init__(self,geom,memory):
        super().__init__(geom,memory)
        self.binding=Binding(geom)
        self.on_frame=None
        self.frame_ready=threading.Event()

    def change(self,epoch):
        changed=self.epoch!=epoch
        super().change(epoch)
        if changed:
            self.frame_ready.set()

    def ingest_frame(self,msg,link):
        _,_,_,slot,token,_,_=msg
        ptr=address(self.memory,slot)
        tag=TAG.unpack(ct.string_at(ptr,TAG.size))
        points=ct.string_at(ptr+TAG.size,SIZE)
        ct.memset(ptr,0,SIZE+TAG.size)
        self.binding.pending=(token,tag,points)
        super().ingest_frame(msg,link)
        if self.binding.pending is not None:raise ValueError("unverified XYZ8 slot")
        # Only the reader thread can add/clear a slot. Tap the exact admission,
        # never an earlier entry in the ring if this one missed its deadline.
        if self.on_frame is not None and self.previous is msg[5]:
            self.on_frame(self.ring[-1])
        self.frame_ready.set()


def versions(reader="direct"):
    if reader not in ("direct","wide","iocp"):raise ValueError("unknown XYZ8 reader")
    return dict(old.versions(reader),xyz=wire.version(),relay=wire.mi.digest(Path(__file__)))


def publisher(spec,grid,key,reader):
    if reader=="direct":return Publisher(spec,grid,key)
    if reader not in ("wide","iocp"):raise ValueError("unknown XYZ8 reader")
    from .. import queued_reader as qr
    # Only replace how the next batch reaches accept(). The exact same
    # byte validator, XYZ8 decoder, generation and delivery remain active.
    class QueuedPublisher(qr.Queued,Publisher):
        pass
    source=QueuedPublisher(spec,grid,key,reader)
    if (not isinstance(source.dec,wire.Decoder) or
            type(source).accept is not wire.Source.accept or
            type(source).ingest is not old.Publish.ingest):
        raise RuntimeError("E99 path changed")
    return source


def _proof(reader, transport):
    if transport is None:
        return versions(reader)
    from ..v19 import compact
    return compact.versions(reader, transport)


def collect(link,memory,stop,spec,grid,reader,transport=None):
    try:
        key=hashlib.sha256(grid).hexdigest()
        if transport is None:
            rx=publisher(spec,grid,key,reader)
            plan=grid_cache.Plan(grid)
            if plan.digest!=key:raise ValueError("grid changed")
            rx.dec.rows=plan.check
        else:
            from ..v19 import compact
            rx=compact.publisher(spec,grid,key,reader,transport)
        rx.delivery=Delivery(memory,link)
        rebinds=old.pump(rx,stop,old.bound_socket,lambda:link.send(("bound",key,_proof(reader,transport))))
        if rx.dec.validated!=rx.delivery.total:raise ValueError("missing validated input")
        details=dict(rx.details(),relay=rx.delivery.detail(),max_lag_ms=rx.max_delay*1e3)
        details.update(rebinds=rebinds,kernel_loss_known=(rx.epochs==0),readers=_proof(reader,transport))
        if rx.epochs:details["discarded_kernel"]=None
        link.send(("end",dict(rx.dec.counts),rx.dec.validated,rx.high_water,details,rx.failure,{}))
        while link.poll(1.):
            if link.recv()=="done":break
    except (EOFError,BrokenPipeError):pass
    except Exception as err:
        try:link.send(("error",type(err).__name__,getattr(err,"winerror",None)))
        except (EOFError,BrokenPipeError,OSError):pass
    finally:link.close()


@contextmanager
def live(geom,grid,*,reader="direct",transport=None,on_frame=None):
    if not isinstance(geom.wire,CloudWire):
        raise ValueError("E99 needs its bound XYZ8 reader")
    proof=_proof(reader,transport)
    ctx=get_context("spawn")
    memory=ctx.RawArray("B",LENGTH)
    link,writer=ctx.Pipe()
    stop=ctx.Event()
    rx=View(geom,memory)
    rx.on_frame=on_frame
    proc=ctx.Process(target=collect,args=(writer,memory,stop,geom.wire,grid,reader,transport),daemon=True)
    bridge=threading.Thread(target=rx.receive,args=(link,),daemon=True)
    proc.start()
    writer.close()
    try:
        if not link.poll(25.):raise TimeoutError("XYZ8 reader init")
        status=link.recv()
        if status!=("bound",hashlib.sha256(grid).hexdigest(),proof) or proof!=_proof(reader,transport):
            raise RuntimeError("XYZ8 reader init "+str(status[:3]))
        bridge.start()
        yield rx
    finally:
        stop.set()
        proc.join(4.)
        if proc.is_alive():
            proc.terminate()
            proc.join(3.)
            rx.failure=rx.failure or "reader stop timeout"
        if not proc.is_alive():proc.close()
        if bridge.ident is not None:bridge.join(3.)
        link.close()
        ct.memset(ct.addressof(memory),0,LENGTH)
        if bridge.is_alive():raise RuntimeError("receiver thread stuck")
