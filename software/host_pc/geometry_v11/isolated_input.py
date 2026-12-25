"""Separate the measured OSC9 input from UI and fitting interpreter stalls.

The default socket ring is unchanged. Optional Win64 ring alternatives
use the same packet validation, CRC, camera grid and sequence checks. Only verified frames travel to this process.
The bounded bridge sends numeric receipts and slot indices on its private
pipe. It never overwrites an unacknowledged slot or writes pixels to disk.
"""
from collections import deque,Counter
from contextlib import contextmanager
from multiprocessing import get_context
import ctypes as ct
import hashlib,socket,threading,time
from contest_record_v9 import Receiver,receipt,STALE,SOURCE
from geometry_v10 import metric_input_v10 as mi
from .area_worker import decode,SIZE,META,Binding
from . import grid_cache

NSLOT=8


class Delivery:
    def __init__(self,memory,link):
        self.memory=memory
        self.link=link
        self.relay_loss=0
        self.pending={}
        self.free=deque(range(NSLOT))
        self.peak=0
        self.total=0

    def poll(self):
        while self.link.poll():
            slot,token=self.link.recv()
            if not token or self.pending.get(slot)!=token:raise ValueError("unexpected slot acknowledgement")
            del self.pending[slot]
            self.free.append(slot)

    def next(self,gen,f,counts):
        self.poll()
        self.total+=1
        if not self.free:
            # Invalidate the presentation epoch. Do not inhibit the native
            # socket or count this as a hardware or Ethernet loss.
            self.relay_loss+=1
            return
        slot=self.free.popleft()
        self.pending[slot]=self.total
        self.peak=max(self.peak,len(self.pending))
        blob=f["raw"]
        if type(blob) is not bytes or len(blob)!=SIZE:raise ValueError("payload length")
        ct.memmove(ct.addressof(self.memory)+slot*SIZE,blob,SIZE)
        self.link.send(("frame",gen,self.relay_loss,slot,self.total,receipt(f),dict(counts)))

    def invalidate(self,gen):
        self.link.send(("reset",gen,self.relay_loss))

    def detail(self):
        return dict(slots=NSLOT,peak=self.peak,frames=self.total,omitted=self.relay_loss)


class Publish(mi.MetricInput):
    def ingest(self,data,peer,now):
        before,number=self.gen,self.dec.validated
        super().ingest(data,peer,now)
        if before!=self.gen:self.delivery.invalidate(self.gen)
        if number!=self.dec.validated:
            if len(self.receipts)!=1:raise ValueError("invalid receipt")
            self.receipts.clear()
            self.delivery.next(self.gen,self.ring[-1],self.dec.counts)

    def outage(self,reason):
        super().outage(reason)
        self.delivery.invalidate(self.gen)


    def drain_socket(self,sock,stop):
        # At 48k packets/s a Python drain-until-empty loop can run forever.
        # At this point the native handle has closed and outage() already
        # invalidated all temporal state. Leave the old descriptor instead.
        stop.renew=True


class Admission:
    def __init__(self,stop):
        self.stop=stop
        self.renew=False

    def is_set(self):return self.renew or self.stop.is_set()


def pump(rx,stop,bind,on_bound):
    attempts=0
    while True:
        with bind() as sock:
            if attempts==0:on_bound()
            gate=Admission(stop)
            rx.closed=False
            rx.run(sock,gate)
            if not gate.renew or stop.is_set() or rx.failure:break
        attempts+=1
    return attempts


def bound_socket():
    sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    try:
        sock.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        if hasattr(socket,"SO_EXCLUSIVEADDRUSE"):
            sock.setsockopt(socket.SOL_SOCKET,socket.SO_EXCLUSIVEADDRUSE,1)
        sock.bind(("",SOURCE[1]))
        return sock
    except BaseException:
        sock.close()
        raise


def versions(reader="direct"):
    from .queued_reader import version
    return dict(receiver=mi.version(),native=version(reader),grid=grid_cache.sha(grid_cache.SOURCE),
                kernel=grid_cache.sha(grid_cache.MODULE))


def collect(link,memory,stop,spec,grid,decoder,reader="direct"):
    try:
        key=hashlib.sha256(grid).hexdigest()
        if reader=="direct":rx=Publish(spec,grid,key)
        else:
            from .queued_reader import Queued
            rx=Queued(spec,grid,key,reader)
        if decoder is not None:
            if not issubclass(decoder,mi.MetricDecoder):raise TypeError("decoder")
            rx.dec=decoder(spec,grid,key)
        rx.delivery=Delivery(memory,link)
        plan=grid_cache.Plan(grid)
        if plan.digest!=key:raise ValueError("grid changed")
        rx.dec.rows=plan.check
        rebinds=pump(rx,stop,bound_socket,lambda:link.send(("bound",key,versions(reader))))
        if rx.dec.validated!=rx.delivery.total:raise ValueError("missing validated input")
        extra={k:getattr(rx.dec,k) for k in ("first","prev","partial","gaps") if hasattr(rx.dec,k)}
        details=dict(rx.details(),relay=rx.delivery.detail(),max_lag_ms=rx.max_delay*1e3)
        details.update(rebinds=rebinds,kernel_loss_known=(rx.epochs==0),readers=versions(reader))
        if rx.epochs:details["discarded_kernel"]=None
        link.send(("end",dict(rx.dec.counts),rx.dec.validated,rx.high_water,details,rx.failure,extra))
        # Wait until the parent has acknowledged all payloads.
        while link.poll(1.):
            msg=link.recv()
            if msg=="done":break
    except (EOFError,BrokenPipeError):pass
    except Exception as exc:
        try:link.send(("error",type(exc).__name__,getattr(exc,"winerror",None)))
        except (EOFError,BrokenPipeError,OSError):pass
    finally:link.close()


class View(Receiver):
    def __init__(self,geom,memory):
        super().__init__(geom.wire)
        self.binding=Binding(geom)
        self.memory=memory
        self.dec.validated=0
        self.high_water=0
        self.last_token=0
        self.last_skip=0
        self.previous=None
        self.epoch=None
        self._details={}
        self.slow=0
        self.shown=0
        self.lag=deque(maxlen=10000)

    def change(self,epoch):
        # Under parent lock. A latest view must not cross packet faults,
        # slot exhaustion, a cleared input, or a decoder restart.
        if self.epoch!=epoch:
            self.gen+=1
            self.ring.clear()
            self.times.clear()
            self.hw.clear()
            self.epoch=epoch
            self.previous=None

    def ingest_frame(self,msg,link):
        _,gen,skipped,slot,token,r,counts=msg
        if not 0<=slot<NSLOT or skipped<self.last_skip or token!=self.last_token+1+skipped-self.last_skip:
            raise ValueError("relay sequence")
        ptr=ct.addressof(self.memory)+slot*SIZE
        raw=ct.string_at(ptr,SIZE)
        ct.memset(ptr,0,SIZE)
        link.send((slot,token))
        f=decode(raw,{k:r[k] for k in META})
        f.update(dline=r["dline"],seconds=r["seconds"])
        self.binding.identity(f)
        now=time.perf_counter()
        age=now-f["seconds"]
        if not age>=-.002 or receipt(f)!=r:raise ValueError("invalid arrival")
        if self.previous is not None and self.epoch==(gen,skipped):
            if (f["frame_id"]-self.previous["frame_id"])&0xffffffff!=1:raise ValueError("sequence without reset")
            if f["generation"]!=self.previous["generation"]:raise ValueError("decoder changed")
        self.last_token=token
        self.last_skip=skipped
        self.lag.append(age*1e3)
        with self.lock:
            self.dec.counts=Counter(counts)
            self.dec.validated=token
            self.receipts.append(r)
            self.change((gen,skipped))
            if age>=STALE:
                self.slow+=1
                self.change(None)
                return
            if not self.ring:self.hw.clear()
            self.previous=r
            self.ring.append(f)
            self.times.append(r["seconds"])
            self.hw.append(r["certificate"]["tick"])
            self.shown+=1

    def details(self):
        lag=sorted(self.lag)
        return dict(self._details,late=self.slow,presented_to_ring=self.shown,
            lag_ms=[lag[int((len(lag)-1)*v)] for v in (.5,.95,1.)] if lag else [],lag_samples=len(lag))

    def receive(self,link):
        try:
            while True:
                msg=link.recv()
                if msg[0]=="frame":self.ingest_frame(msg,link)
                elif msg[0]=="reset":
                    with self.lock:self.change((msg[1],msg[2]))
                elif msg[0]=="end":
                    _,counts,total,self.high_water,self._details,self.failure,extra=msg
                    if self.shown+self.slow+self._details["relay"]["omitted"]!=total:
                        raise ValueError("relay accounting")
                    self.dec.counts=Counter(counts)
                    self.dec.validated=total
                    for k,v in extra.items():setattr(self.dec,k,v)
                    link.send("done")
                    return
                else:raise RuntimeError("reader "+str(msg[:3]))
        except Exception as exc:self.failure=type(exc).__name__+" "+str(exc)[:98]
        finally:
            with self.lock:
                self.closed=True
                self.gen+=1
                self.ring.clear()
            link.close()


@contextmanager
def live(geom,grid,*,decoder=None,reader="direct"):
    ctx=get_context("spawn")
    memory=ctx.RawArray("B",NSLOT*SIZE)
    link,writer=ctx.Pipe()
    stop=ctx.Event()
    rx=View(geom,memory)
    proc=ctx.Process(target=collect,args=(writer,memory,stop,geom.wire,grid,decoder,reader),daemon=True)
    bridge=threading.Thread(target=rx.receive,args=(link,),daemon=True)
    proc.start()
    writer.close()
    try:
        if not link.poll(25.):raise TimeoutError("UDP process initialization")
        status=link.recv()
        if status!=("bound",hashlib.sha256(grid).hexdigest(),versions(reader)):
            raise RuntimeError("OSC9 reader init "+str(status[:1]))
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
        ct.memset(ct.addressof(memory),0,NSLOT*SIZE)
        if bridge.is_alive():raise RuntimeError("receiver thread stuck")
