"""Differential OS-aware correctness tests. All payloads are generated here."""
import sys, random, struct, zlib, time, socket, threading, hashlib
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
import udp_contest_v9 as wire
from contest_record_v9 import Receiver
from geometry_v10.input_v10 import LocalReceiver,HEADER,STRIDE,signature,SOURCE
from contextlib import closing

PAYLOAD=bytes([1,2,1,2,7,4,130])*192
CRC=zlib.crc32(PAYLOAD*1600)

def frame(seq,tick):
    c=wire.CERT.pack(tick,42,1829,1830,700000,689000,0,0,1031,0,0,0xcfff,
                     0,0,0,0,0,0,0,900000)
    return [wire.HEAD.pack(b"OSC9",seq,k,1600,640,480,0,1,0,CRC if k==1599 else 0,
                12+int(k==1599),6,7,2)+(c if k==1599 else wire.ZERO)+PAYLOAD for k in range(1600)]

def altered(b,j):
    return b[:j]+bytes([b[j]^1])+b[j+1:]

def differential():
    ref=Receiver(wire.Profile())
    fast=LocalReceiver(wire.Profile())
    rng=random.Random(70042)
    first=-3
    stamp=0.
    total=0
    def check(r):
        d=r.dec
        return (d.generation,dict(d.counts),d.last,d.last_stamp,d.current,d.last_complete,d.last_time,r.gen,
                r.baseline,[(f["frame_id"],f["crc32"],f["seconds"],f["generation"]) for f in r.ring])
    for case in range(39):
        blocks=frame((first+case)&0xffffffff,1+case*900000)
        foreign=set()
        deadline={}
        if case==2:blocks[300],blocks[1400]=blocks[1400],blocks[300]
        if case==3:blocks.reverse()
        if case==4:blocks.insert(66,blocks[65])
        if case==5:blocks.insert(204,altered(blocks[203],1354))
        if case==6:blocks.pop(100)
        if case==7:blocks.pop(-1)
        if case==8:blocks.pop(0)
        if case==9:foreign.add(357)
        if case==10:blocks[20]=blocks[20][:100]
        if case==11:blocks[1212]=altered(blocks[1212],1267)
        if case==12:deadline[500]=.2
        if case==13:deadline[771]=-.12
        if case==14:deadline[900]=.75
        if case==15:
            blocks[8],blocks[-1]=blocks[-1],blocks[8]
            blocks.insert(11,altered(blocks[8],32))
        if 16<=case<=30:
            i=123+case
            blocks[i]=altered(blocks[i],(0,4,8,9,10,15,16,21,22,24,28,29,30,31,95)[case-16])
        if case==31:blocks[-1]=altered(blocks[-1],68)
        if case==32:
            # A new sequence arrives before the previous one completes.
            blocks[72]=frame(454,1212321)[72]
        if case==33:stamp+=.72
        if case==34:
            for i in range(55):
                x=rng.randrange(0,1598)
                blocks[x],blocks[x+1]=blocks[x+1],blocks[x]
        if case==35:
            for i in (22,88,200):blocks.insert(i+1,blocks[i])
        j=0
        while j<len(blocks):
            size=min(len(blocks)-j,rng.randrange(1,257))
            for k in range(size):
                packet=blocks[j+k]
                stamp+=1./48000+deadline.get(j+k,0)
                good=j+k not in foreign
                ref.ingest(packet,SOURCE if good else None,stamp)
                offset=k*STRIDE
                HEADER.pack_into(fast.batch,offset,stamp,len(packet),good)
                fast.raw[offset+16:offset+16+len(packet)]=packet
            fast.accept(size)
            total+=size
            assert check(ref)==check(fast),(case,j,check(ref),check(fast))
            if ref.dec.current is not None:
                assert ref.dec.pieces==fast.dec.pieces and ref.dec.remaining==fast.dec.remaining
            j+=size
        assert list(ref.receipts)==list(fast.receipts)
        assert [f["raw"] for f in ref.ring]==[f["raw"] for f in fast.ring]
    assert fast.fast_count>10000 and len(fast.ring) and fast.dec.counts["crc"]>=1
    print("PASS",total,"datagrams,",fast.fast_count,"fast slots,",dict(fast.dec.counts),flush=True)


def loopback():
    # Hold the consumer behind a real local *loopback* producer until the
    # native spool is full. Nothing is sent over a physical network.
    class Lag(LocalReceiver):
        gate=threading.Event()
        blocked=threading.Event()
        def accept(self,n):
            if not self.gate.is_set():
                self.blocked.set()
                if not self.gate.wait(7):raise RuntimeError("did not release consumer")
            super().accept(n)
    def udp():
        s=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
        s.bind(("127.0.0.1",0))
        return s
    stop=threading.Event()
    r=Lag(wire.Profile())
    def wait(pred):
        end=time.perf_counter()+4
        while not pred() and time.perf_counter()<end and not r.closed:
            stop.wait(.004)
        assert pred(),(r.failure,r.details(),r.dec.counts)
    with closing(udp()) as tx,closing(udp()) as s:
        dest=s.getsockname()
        def send(payload):
            assert tx.sendto(payload,dest)==len(payload)
        w=threading.Thread(target=r._run,args=(s,stop,tx.getsockname()),daemon=True)
        w.start()
        try:
            b=frame(1,45000)
            for p in b[:64]:send(p)
            wait(r.blocked.is_set)
            for i in range(12500):
                send(b[i%1600])
                if i%64==0:stop.wait(.0005)
            r.gate.set()
            wait(lambda:r.epochs==1)
            stop.wait(.10)
            assert not r.ring and not r.receipts and r.dec.counts["spool_overrun"]==1
            # Windows event waits can take a full 15.6 ms tick. Twenty-five
            # such waits exceed the real receiver's 145 ms frame deadline.
            t0=time.perf_counter()
            for p in frame(2,945000):send(p)
            print("loopback send ms",1000*(time.perf_counter()-t0),flush=True)
            wait(lambda:len(r.ring)==1)
            f=r.ring[-1]
            assert f["frame_id"]==2 and f["raw"]==PAYLOAD*1600 and f["crc32"]==CRC
        finally:
            r.gate.set();stop.set();w.join(2)
        assert not r.failure and r.closed and r.high_water==8192
        print("PASS forced full queue, invalidation, exact new frame, closed",r.details(),flush=True)

if __name__=="__main__":
    print(signature(),flush=True)
    differential()
    loopback()
