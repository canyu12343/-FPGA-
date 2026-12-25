"""Bounded shared-memory localization. One original OSC9 frame per slot.

Only numeric certificates, identity and algorithm results cross private pipes.
Frame pixels stay in RAM. The immutable copy is reconstructed and validated
in the worker. The same worker cannot take another job before acknowledgement.
"""
from collections import deque
from types import SimpleNamespace
from multiprocessing import get_context
import ctypes as ct
import time
import cv2
import numpy as np
from geometry_v10.metric_scene_v10 import FrameGeometry
from udp_contest_v9 import DTYPE
from . import current_position,face_native,measure

SIZE=640*480*7
META=("frame_id","crc32","generation","width","height","cfg_epoch","calib_id","flags","frac","certificate")


class Binding:
    identity=FrameGeometry.identity

    def __init__(self,geom):
        self.cam=measure.camera(geom)
        self.wire=SimpleNamespace(epoch=geom.wire.epoch,calib_id=geom.wire.calib_id,flags=geom.wire.flags)


def decode(blob,header):
    if type(blob) is not bytes or len(blob)!=SIZE or set(header)!=set(META):raise ValueError("pixel layout")
    a=np.frombuffer(blob,DTYPE).reshape(480,640)
    return dict(header,raw=blob,**{name:a[name] for name in DTYPE.names})


def execute(memory,header,binding):
    begin=time.perf_counter()
    f=decode(bytes(memory),header)
    estimate=current_position.locate(f,binding,True)
    return dict(estimate,method="fast",frame=measure.identity(f),accuracy_verified=False,
                compute_ms=1000.*(time.perf_counter()-begin))


def child(link,memory,binding):
    # Multiprocessing spawn imports this module; it never opens a camera.
    cv2.setNumThreads(1)
    try:
        if not face_native.attach():raise RuntimeError("worker localization unavailable")
        link.send(("ready",face_native.sha(face_native.MODULE)))
        while True:
            msg=link.recv()
            if msg is None:return
            token,header=msg
            try:
                result=execute(memory,header,binding)
                link.send((token,result,None))
            except Exception as exc:
                link.send((token,None,type(exc).__name__))
    except (EOFError,BrokenPipeError):pass
    finally:link.close()


class Slot:
    def __init__(self,context,binding):
        self.buffer=context.RawArray("B",SIZE)
        self.link,client=context.Pipe()
        self.task=None
        self.proc=context.Process(target=child,args=(client,self.buffer,binding),daemon=True)
        self.proc.start()
        client.close()

    def handshake(self):
        if not self.link.poll(25.) or self.link.recv()!=("ready",face_native.sha(face_native.MODULE)):
            raise RuntimeError("worker startup")

    def send(self,token,f,ctx):
        if self.task is not None:raise RuntimeError("busy slot")
        blob=f["raw"]
        if type(blob) is not bytes or len(blob)!=SIZE:raise ValueError("frame size")
        ct.memmove(ct.addressof(self.buffer),blob,SIZE)
        self.task=(token,measure.identity(f),ctx)
        self.link.send((token,{k:f[k] for k in META}))

    def receive(self):
        token,expected,ctx=self.task
        other,result,error=self.link.recv()
        ct.memset(ct.addressof(self.buffer),0,SIZE)
        self.task=None
        if token!=other or error or not result or result["frame"]!=expected:
            raise RuntimeError("localization protocol "+str(error))
        return ctx,result

    def close(self):
        try:
            if self.proc.is_alive():self.link.send(None)
        except (EOFError,BrokenPipeError,OSError):pass
        self.proc.join(2.)
        if self.proc.is_alive():
            self.proc.terminate()
            self.proc.join(3.)
        self.link.close()
        if not self.proc.is_alive():self.proc.close()
        ct.memset(ct.addressof(self.buffer),0,SIZE)
        self.task=None


class Pool:
    """Submit and reap in wire order. No work queues in machine or on disk."""
    def __init__(self,geom,count):
        if count not in (1,2):raise ValueError("one or two exposure slots")
        self.geom=geom
        self.count=count
        self.slots=[]
        self.busy=deque()
        self.free=deque()
        self.index=0

    def __enter__(self):
        try:
            ctx=get_context("spawn")
            for _ in range(self.count):self.slots.append(Slot(ctx,Binding(self.geom)))
            for slot in self.slots:slot.handshake()
            self.free.extend(self.slots)
            return self
        except BaseException:
            self.__exit__(None,None,None)
            raise

    def __exit__(self,*args):
        for slot in self.slots:slot.close()
        self.slots.clear()
        self.free.clear()
        self.busy.clear()

    def send(self,f,ctx):
        # One transport/geometry check in each process. Caller owns all references.
        self.geom.identity(f)
        slot=self.free[0]
        self.index+=1
        slot.send(self.index,f,ctx)
        self.busy.append((time.perf_counter(),self.free.popleft()))

    def ready(self,wait=0.):
        if not self.busy:return False
        t,slot=self.busy[0]
        if slot.link.poll(wait):return True
        if time.perf_counter()-t>2. or not slot.proc.is_alive():raise RuntimeError("worker_timeout")
        return False

    def take(self):
        t,slot=self.busy[0]
        reply=slot.receive()
        self.busy.popleft()
        self.free.append(slot)
        return reply
