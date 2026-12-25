"""No socket. Known chart bytes, false epochs, bit errors and wrong-grid controls."""
import sys,time,hashlib,zlib,random
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
from geometry_v10 import row_input as driver,vertical_fit as reg
from test_local_receiver import wire,Receiver,altered,HEADER,STRIDE,SOURCE
import numpy as np

def profile(coeff):
    blob=reg.nodes(coeff).tobytes()
    return wire.Profile(epoch=2+zlib.crc32(blob)%254),blob,hashlib.sha256(blob).hexdigest()

def image(seed,coeff):
    r=np.zeros((480,640),dtype=wire.DTYPE)
    rng=np.random.default_rng(seed)
    for eye in ("raw_left","raw_right"):r[eye]=rng.integers(0,256,(480,640),dtype="u1")
    r["left"][:-1,:-1]=r["raw_left"][:-1,:-1]
    r["right"],_=reg.chart_inverse(r["raw_right"],coeff)
    r["disp_q"]=1031
    r["conf"]=130
    return r

def packets(buf,profile,seq=100,tick=100):
    c=wire.CERT.pack(tick,42,1829,1830,700000,689000,0,0,1031,0,0,0xcfff,
                     0,0,0,0,0,0,0,900000)
    crc=zlib.crc32(buf)
    return [wire.HEAD.pack(b"OSC9",seq,k,1600,640,480,0,profile.epoch,0,crc if k==1599 else 0,
                12+int(k==1599),6,7,2)+(c if k==1599 else wire.ZERO)+buf[k*1344:(k+1)*1344] for k in range(1600)]

def deliver(fast,blocks,ref=None):
    cur=0
    rng=random.Random(32)
    while cur<len(blocks):
        size=min(rng.randint(1,256),len(blocks)-cur)
        for i in range(size):
            pkt=blocks[cur+i]
            at=4.+(cur+i)/48000.
            if ref is not None:ref.ingest(pkt,SOURCE,at)
            off=i*STRIDE
            HEADER.pack_into(fast.batch,off,at,len(pkt),1)
            fast.raw[off+16:off+16+len(pkt)]=pkt
        fast.accept(size)
        cur+=size
        if ref is not None:
            assert fast.dec.counts==ref.dec.counts
            assert fast.dec.current==ref.dec.current and fast.dec.generation==ref.dec.generation
            if ref.dec.current is not None:assert ref.dec.pieces==fast.dec.pieces
            assert list(fast.receipts)==list(ref.receipts)

def test():
    driver.build()
    for j,a in enumerate(([1.,0.,0.],[-.375,.8,.2],[1.5,-.9,-1.35],[0.,1.5,-1.5])):
        p,blob,key=profile(a)
        buf=image(4+j,a).tobytes()
        dec=driver.RowDecoder(p,blob,key)
        assert dec.rows(buf)==0 and dec.rows(buf[1:])<0
        assert dec.rows(altered(buf,7*(640*45+34)+2))==1
        assert dec.rows(altered(buf,7*(640*41+74)+3))==1
        try:driver.RowDecoder(wire.Profile(),blob,key)
        except ValueError:pass
        else:raise AssertionError("identity accepted")
        try:driver.RowDecoder(p,altered(blob,4),key)
        except ValueError:pass
        else:raise AssertionError("changed table")
    t0=time.perf_counter()
    for i in range(60):assert dec.rows(buf)==0
    print("PASS both luma checks, ms per VGA pair",round((time.perf_counter()-t0)*1000/60,3))
    total=0
    for j in range(10):
        ref=Receiver(p)
        rx=driver.RowInput(p,blob,key)
        t=packets(buf,p)
        if j==1:t.reverse()
        if j==2:t.pop(52)
        if j==3:t[202]=altered(t[202],21)
        if j==4:t[560]=altered(t[560],1343)
        if j==5:t.insert(55,t[54])
        if j==6:t=packets(buf,wire.Profile())
        if j==7:t[0]=altered(t[0],19)
        if j==8:t[212],t[213]=t[213],t[212]
        if j==9:t[-1]=altered(t[-1],29)
        deliver(rx,t,ref)
        if j in (0,1,8):assert rx.dec.validated==1
        elif j!=5:assert rx.dec.validated==0
        total+=len(t)
    rx=driver.RowInput(p,blob,key)
    # Correct end-to-end frame CRC but a different vertical phase.
    try:deliver(rx,packets(image(24,[1.,-.5,.75]).tobytes(),p))
    except ValueError as ex:assert "row calibration" in str(ex)
    else:raise AssertionError("wrong map accepted")
    assert not rx.ring and not rx.receipts and rx.dec.counts["row_fault"]==1
    print("PASS",total,"packets differential, CRC-valid wrong map rejected")

if __name__=="__main__":test()
