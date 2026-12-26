"""Loopback restart. Force a genuine full IOCP ring and inject a socket-side ENOBUFS.

Uses independent ports on 127.0.0.1 only. The official rig, network port, raw
archives and previously generated fixture folders are not involved.
"""
from contextlib import nullcontext
import socket
import threading
import time
from unittest.mock import patch
from zlib import crc32

from dev_roll import require
from geometry_v11 import isolated_input
from geometry_v11.v19 import queue_epoch as q
from test_compact import fixture, vectors, new


def check_errors():
    good={"unexpected":0}
    require(q.disposition("no_buffers",-10055,good)=="socket_no_buffers" and
            q.disposition("no_buffers",-10055,{"unexpected":1})=="socket_no_buffers" and
            q.disposition("no_buffers",q.qr.CAP,good)=="spool_overrun" and
            q.disposition(None,123,good) is None, "fault classification")
    for cause,value,other in [(None,-10054,0),("no_buffers",-10055,2),
                              ("no_buffers",300,0),(None,200,1),
                              ("no_buffers",q.qr.CAP,1),(None,q.qr.CAP+1,0)]:
        try:
            q.disposition(cause,value,{"unexpected":other})
        except OSError:
            continue
        raise AssertionError("unrelated fault accepted")


class Observations:
    def __init__(self):
        self.cuts=[]
        self.accepted=[]

    def invalidate(self,gen):
        self.cuts.append(gen)

    def next(self,gen,f,counts):
        self.accepted.append((gen,f["frame_id"],f["crc32"],crc32(f["xyz8"])))


def exercise(mode,inject,geom,grid,data):
    packets=[r[0][mode] for r in data]
    broken=threading.Event()
    release=threading.Event()
    reopen=threading.Event()
    stop=threading.Event()
    errors=[]
    address=None
    rx=new(geom,grid,mode,"iocp")
    rx.delivery=Observations()
    sender=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    sender.bind(("127.0.0.1",0))
    def bind():
        nonlocal address
        endpoint=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        endpoint.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        endpoint.setsockopt(socket.SOL_SOCKET,socket.SO_EXCLUSIVEADDRUSE,1)
        endpoint.bind(address or ("127.0.0.1",0))
        if address is None:
            address=endpoint.getsockname()
        else:
            reopen.set()
        return endpoint
    def wait_until(n):
        until=time.perf_counter()+4
        while rx.dec.validated<n and time.perf_counter()<until:
            time.sleep(.003)
        require(rx.dec.validated==n,"unexpected delivery "+str(rx.dec.counts))
    def write(items):
        for i,p in enumerate(items):
            sender.sendto(p,address)
            if i%40==39:
                time.sleep(.0009)
    def transmit():
        try:
            write(packets[0])
            wait_until(1)
            write(packets[1][:256])
            require(broken.wait(3.),"consumer did not pause")
            if not inject:
                # No socket send outside the loopback adapter. Block the
                # consumer, not the IOCP thread. The library must fill CAP.
                for _ in range(15):
                    write(packets[1])
            release.set()
            require(reopen.wait(6.),"missing new epoch")
            # Provide the suffix alone. The first epoch's prefix must
            # never complete a frame after re-opening the listener.
            write(packets[1][256:])
            write(packets[2])
            wait_until(2)
        except BaseException as e:
            errors.append(str(e))
        finally:
            release.set()
            stop.set()
    original=rx.accept
    def pause(n):
        original(n)
        if rx.dec.validated==1 and rx.dec.current is not None and not broken.is_set():
            broken.set()
            require(release.wait(6.),"test pause timeout")
    rx.accept=pause
    def reader(sock,gate):
        rx._run(sock,gate,sender.getsockname())
    rx.run=reader
    class Inject(q.Session):
        def read(self,batch):
            if broken.is_set() and not reopen.is_set():
                self.injected=True
                return -q.ENOBUFS
            return super().read(batch)

        def finish(self):
            peak,stats=super().finish()
            require(peak>=0,"unexpected native failure")
            if getattr(self,"injected",False):
                return -q.ENOBUFS,stats
            return peak,stats

    worker=threading.Thread(target=transmit,daemon=True)
    try:
        with patch.object(q,"Session",Inject) if inject else nullcontext():
            n=isolated_input.pump(rx,stop,bind,worker.start)
            worker.join(8.)
    finally:
        sender.close()
    reason="socket_no_buffers" if inject else "spool_overrun"
    require(not errors and not rx.failure and not worker.is_alive(),
            "reader paused "+str((errors,rx.failure)))
    require(rx.epochs==n==1 and rx.totals[reason]==1 and rx.delivery.cuts and
            (inject or rx.high_water==q.qr.CAP),"retry evidence")
    a,b=rx.delivery.accepted
    require(a[0]<b[0] and [a[1:],b[1:]]==[(20+i,crc32(data[i][1]),crc32(data[i][2])) for i in (0,2)],
            "fragments crossed epochs")
    print("PASS",mode,reason,"new socket, reset, intact IDs 20/22, partial ID 21 discarded")


if __name__=="__main__":
    check_errors()
    geom,grid=fixture()
    data=[vectors(geom,grid,20+i,900000+642513*i) for i in range(3)]
    for mode in ("OSR1","OSR2"):
        for fake in (True,False):
            exercise(mode,fake,geom,grid,data)
