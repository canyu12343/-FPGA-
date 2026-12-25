"""Win64 station fault-injection test. No board address, traffic or performance inference."""
import socket,threading,time,sys,struct
from check_contest_stream import ROOT,load,packets,SIM,SMOKE
sys.path.insert(0,str(ROOT/"software/host_pc"))
from contest_native_v9 import BufferedReceiver,library,names,digest
from udp_contest_v9 import Profile


def loopback():
    s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,8<<20)
    s.bind(("127.0.0.1",0))
    return s


def main():
    expected=load()
    wire=(SIM/SMOKE/"1_310_0/frames.wire").read_bytes()
    chunks=list(packets(wire))
    assert len(chunks)==1600
    rx=BufferedReceiver(Profile())
    event=threading.Event()
    def expect(predicate):
        until=time.perf_counter()+3.
        while time.perf_counter()<until:
            if rx.closed:raise RuntimeError(rx.failure)
            if predicate():return
            event.wait(.002)
        raise AssertionError((dict(rx.dec.counts),rx.seen))
    def count(k,n):expect(lambda:rx.dec.counts.get(k,0)>=n)
    def seq(p,i):return p[:4]+struct.pack(">I",i)+p[8:]
    with loopback() as sink,loopback() as src,loopback() as other:
        addr=sink.getsockname()
        worker=threading.Thread(target=rx._run,args=(sink,event,src.getsockname()),daemon=True)
        worker.start()
        try:
            # A correct payload from another source port is still foreign.
            other.sendto(chunks[0],addr)
            count("foreign",1)
            src.sendto(chunks[0][:-1],addr)
            count("size",1)
            src.sendto(chunks[0]+b"extra",addr)
            count("size",2)
            # One fragmented sequence with conflicting data must close the generation.
            src.sendto(chunks[0],addr)
            src.sendto(chunks[0][:-1]+bytes([chunks[0][-1]^5]),addr)
            count("conflict",1)
            assert not rx.read(time.perf_counter())[1] and "complete" not in rx.dec.counts
            # Terminal precedes the rest of the frame; a duplicated block carries identical data.
            for i in [1599,60,*range(1599)]:
                src.sendto(seq(chunks[i],2),addr)
            count("complete",1)
            _,data,_,counts=rx.read(time.perf_counter())
            assert len(data)==1 and data[0]["raw"]==expected["raw"] and data[0]["frame_id"]==2
            assert counts["duplicate"]==1 and counts["complete"]==1
            src.sendto(seq(chunks[0],3),addr)
            src.sendto(b"",addr)
            count("size",3)
            assert not rx.read(time.perf_counter())[1]
        finally:
            event.set()
            worker.join(2.)
    assert not worker.is_alive() and rx.closed and not rx.failure and 0<rx.high_water<=8192
    assert rx.seen==1608 and rx.dec.counts["complete"]==1
    print("PASS local Winsock reader and decoder",dict(rx.dec.counts),digest(names()[0]))


if __name__=="__main__":main()
