"""V19 IOCP recovery for an exhausted socket, with a hard epoch cut.

The legacy DLL encodes its ring overrun and a WinSock ENOBUFS differently
at queue_close: only the former returns the capacity. Do not infer ring
saturation from queue_take. Never deliver a partial or previous-epoch frame.
"""
import time

from .. import queued_reader as qr


ENOBUFS = 10055


class Session(qr.Session):
    def finish(self):
        if self.mode!="iocp" or not self.p:
            raise RuntimeError("no owned queue")
        p,self.p=self.p,None
        values=qr.Vector()
        # The worker drains all outstanding native completions before returning.
        peak=self.lib.queue_close(p,values)
        return peak,dict(zip(qr.STATS,values,strict=True))


def disposition(reason,peak,stats):
    # A rejected receive posts no completion. A failed completion increments
    # unexpected once. The DLL exposes only the first error code, so two
    # failed completions can't be assumed to have the same cause.
    if peak == -ENOBUFS and stats["unexpected"] in (0,1):
        return "socket_no_buffers"
    if peak < 0 or peak > qr.CAP or stats["unexpected"]:
        raise OSError("unrecognised queue result "+str(peak))
    if reason=="no_buffers":
        if peak!=qr.CAP:
            raise OSError("unconfirmed IOCP exhaustion")
        return "spool_overrun"
    return reason


class Recoverable(qr.Queued):
    def _serve(self,session,stop):
        while not stop.is_set():
            n=session.read(self.batch)
            if n==-ENOBUFS:
                return "no_buffers"
            if n<0:
                raise OSError("UDP error "+str(-n))
            now=time.perf_counter()
            if not n:
                self.ingest(None,None,now)
                continue
            self.seen+=n
            lag=now-qr.base.HEADER.unpack_from(self.raw)[0]
            if lag<-.002:
                raise ValueError("receiver clock")
            self.max_delay=max(self.max_delay,lag)
            if lag>.30:
                return "stale_batch"
            self.accept(n)
        return None

    def _run(self,sock,stop,peer):
        try:
            if self.mode!="iocp" or not hasattr(stop,"renew"):
                raise RuntimeError("isolated IOCP admission required")
            sock.setblocking(True)
            if stop.is_set():
                return
            before=self.dec.validated
            session=Session(self.lib,self.mode,sock,peer)
            try:
                reason=self._serve(session,stop)
            finally:
                # Invalid data, bad peer and clock failures still propagate.
                # A simultaneous close error cannot turn them into a retry.
                peak,stats=session.finish()
                for k,n in stats.items():
                    prior=self.totals.get(k,0)
                    self.totals[k]=max(n,prior) if k=="ready_peak" else prior+n
                if peak>=0:
                    self.high_water=max(self.high_water,peak)
            fault=disposition(reason,peak,stats)
            if fault:
                self.totals[fault]=self.totals.get(fault,0)+1
                self.outage(fault)
                # outage() invalidates the pending decoder, history and relay.
                # Stop consuming this socket before backoff. All buffered data
                # will be discarded when pump closes it and binds a fresh one.
                self._misses=(0 if self.dec.validated>before else min(6,getattr(self,"_misses",0)+1))
                self.drain_socket(sock,stop)
                if self._misses:
                    stop.stop.wait(min(.5,.01*(1<<self._misses)))
        except Exception as e:
            self.failure=str(e) or type(e).__name__
        finally:
            with self.lock:
                self.gen+=1
                self.ring.clear()
                self.closed=True
