"""Order, peer filtering, lengths, truncation, wrap and cancellation on local ephemeral ports only."""
from dev_pixels import require,stamp,time,get,Path
from geometry_v11.queued_reader import base,Session,version,library,CAP,DEPTH
import ctypes as ct
import socket,threading,struct,hashlib

LOCAL=("127.0.0.1",0)

def packet(i):
    n=(1,24,31,60,96,1439,1441,1600,0,0)[i%10] if i<10 else 1440
    return (struct.pack("<I",i)+hashlib.shake_128(str(i).encode()).digest(n))[:n]


def test(mode):
    lib=library(mode)
    with socket.socket(type=socket.SOCK_DGRAM) as good,socket.socket(type=socket.SOCK_DGRAM) as other:
        good.bind(LOCAL)
        other.bind(LOCAL)
        def open_one():
            x=socket.socket(type=socket.SOCK_DGRAM)
            x.setsockopt(socket.SOL_SOCKET,socket.SO_RCVBUF,16<<20)
            x.bind(LOCAL)
            return x
        for _ in range(8):
            with open_one() as sock:
                s=Session(lib,mode,sock,good.getsockname())
                time.sleep(.012)
                peak=s.close()
                require(not peak and (not s.stats or s.stats["notifications"]==s.stats["posts"]==DEPTH),
                     "pending completion leak")
        with open_one() as sock:
            peer=sock.getsockname()
            data=ct.create_string_buffer(base.STRIDE*base.BATCH)
            # Read oversized packets both before and after the first native post.
            for i in range(8):good.sendto(packet(i),peer)
            rx=Session(lib,mode,sock,good.getsockname())
            n=2*CAP+73
            failures=[]
            def send():
                try:
                    for i in range(8,n):
                        if i%72==0:time.sleep(.001)
                        (good if i%189 else other).sendto(packet(i),peer)
                    good.sendto(bytes(2050),peer)
                except BaseException as exc:failures.append(str(exc))
            t=threading.Thread(target=send,daemon=True)
            t.start()
            last=time.perf_counter()-3
            end=time.monotonic()+20
            j=0
            buf=memoryview(data).cast("B")
            try:
                while j<n+1 and time.monotonic()<end:
                    count=rx.read(data)
                    require(0<=count<=base.BATCH,"read failure "+str(count))
                    for i in range(count):
                        a=i*base.STRIDE
                        sec,size,match=base.HEADER.unpack_from(buf,a)
                        want=packet(j) if j<n else bytes(2050)
                        if len(want)>1440:want=b""
                        require(last<=sec<=time.perf_counter()+.002,"backwards clock")
                        require(match==int(j<8 or j==n or j%189!=0) and size==len(want) and
                           buf[a+16:a+base.STRIDE]==want.ljust(1440,b"\0"),
                           "length/sequence/peer "+str((j,size,match)))
                        last=sec
                        j+=1
                t.join(3.)
                require(j==n+1 and not t.is_alive() and not failures,"partial")
            finally:peak=rx.close()
            if rx.stats:
                m=rx.stats
                require(m["packets"]==n+1 and m["unexpected"]==0 and m["partial"]==3 and
                        m["posts"]==n+1+DEPTH and m["closed_pending"]==DEPTH,"completion counts")
            print("PASS",mode,j,"peak",peak,"cancelled eight idle sessions",rx.stats)


if __name__=="__main__":
    for m in ("direct","wide","iocp"):test(m)
