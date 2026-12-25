"""OSR1 verification using generated eyes. No socket, sensor or board image."""
import sys,time,json,zlib,hashlib,random
from pathlib import Path
from row_observation import profile
from active_receiver_v10 import ACTIVE
from geometry_v10 import row_unpack_v10 as tx
from test_row_input import image,packets,deliver,altered
from test_local_receiver import wire,Receiver,HEADER,STRIDE,SOURCE
import numpy as np
def packed(raw,osc):
    # Independent packing rule from the byte lanes, including one witness.
    assert len(raw)==7*640*480
    fields=np.frombuffer(raw,dtype="u1").reshape(-1,28)
    body=np.empty((len(fields),21),"u1")
    body[:,:20]=fields[:,[7*k+i for k in range(4) for i in (0,1,4,5,6)]]
    body[:,20]=fields[:,24]
    data=body.tobytes()
    ct=osc[-1][32:96]
    magic,seq,k,c,w,h,cal,epoch,sk,crc,*_=wire.HEAD.unpack_from(osc[-1])
    assert (magic,w,h,c,k,cal,epoch,sk)==(b"OSC9",640,480,1600,1599,0,89,0)
    return [wire.HEAD.pack(b"OSR1",seq,i,1200,w,h,0,89,sk,crc if i==1199 else 0,
            12+int(i==1199),6,21,3)+(ct if i==1199 else wire.ZERO)+data[1344*i:1344*(i+1)] for i in range(1200)]
def simulate(cfg,grid,key,coef):
    tx.old.build()
    print("decoder",tx.build()["dll"],key,flush=True)
    fast=tx.PackedInput(cfg,grid,key)
    good=0
    for j in range(4):
        im=image(113+j,coef)
        vals=np.random.default_rng(322+j).integers(1,1031,im.shape,dtype="u2")
        vals[0,0]=1031
        im["disp_q"]=vals
        raw=im.tobytes()
        osc=packets(raw,cfg,(0xfffffffe+j)&0xffffffff,100+900000*j)
        msg=packed(raw,osc)
        if j==1:msg.reverse()
        if j==2:msg[9],msg[710]=msg[710],msg[9]
        if j==3:msg.insert(15,msg[14])
        for packet in msg:
            f=fast.dec.push(packet,SOURCE,4+j*.034)
            if f is not None:
                assert raw==f["raw"] and f["wire"]=="OSR1" and f["decoded_luma"]
                assert f["crc32"]==zlib.crc32(raw) and f["certificate"]["tick"]==100+900000*j
                good+=1
    assert good==4 and fast.dec.witnesses==4*76800 and fast.dec.generation==0
    # Speed measurements exclude generating the synthetic input and include the frame check.
    print("byte exact",good,"raw bytes",good*len(raw),"witness",fast.dec.witnesses,flush=True)
    msg=packed(raw,osc)
    wire_size=0
    for mode in range(28):
        a=tx.PackedInput(cfg,grid,key)
        b=Receiver(cfg);b.dec=tx.PackedDecoder(cfg,grid,key)
        trials=msg.copy()
        allowed=mode in (0,1,2,3,4)
        if mode==1:trials.reverse()
        if mode==2:trials.insert(55,trials[54])
        if mode==3:trials[1],trials[789]=trials[789],trials[1]
        if mode==4:random.Random(853).shuffle(trials)
        if mode==5:trials.pop(56)
        if mode==6:trials[-1]=altered(trials[-1],28)
        if mode==7:trials[0]=osc[0]
        if mode==8:trials[17]=altered(trials[17],96+20)
        if mode==9:trials[331]=altered(trials[331],96+17)
        if mode==10:trials.insert(551,altered(trials[550],99))
        if mode==11:trials[57]=trials[57][:367]
        if mode==12:trials[-1]=altered(trials[-1],56)
        if mode==13:trials.pop(-1)
        if mode==14:trials[13],trials[-1]=trials[-1],trials[13];trials.insert(14,altered(trials[13],34))
        if mode>=15:trials[118]=altered(trials[118],(0,7,8,10,12,14,16,20,24,28,29,30,31)[mode-15])
        wire_size+=len(trials)
        deliver(a,trials,b)
        assert a.dec.validated==int(allowed),(mode,a.dec.counts)
        assert bool(a.ring)==allowed
        if mode==0:assert a.fast_count==1198 and a.ring[-1]["raw"]==raw
        if mode==8:assert a.dec.counts['witness']==1
        if mode==9:assert a.dec.counts['crc']==1
    print("PASS",wire_size,"differential packets")
    for corrected_pixel in (2,3):
        rr=altered(raw,7*(640*23+64)+corrected_pixel)
        crc_packets=packed(rr,packets(rr,cfg))
        a=tx.PackedInput(cfg,grid,key)
        deliver(a,crc_packets)
        assert a.dec.validated==0 and a.dec.counts['crc']==1
    # Counter wrap, stale, wrong port, changed certificate, partial-frame timeout.
    dec=tx.PackedDecoder(cfg,grid,key)
    dec.push(msg[0],("127.0.0.1",52010),1.)
    assert dec.counts['foreign']==1 and dec.current is None
    dec.push(msg[0],SOURCE,1.)
    dec.push(msg[1],SOURCE,1.2)
    assert dec.current is None and dec.counts["timeout"]==1
    dec.expire(2.)
    assert dec.last is None and dec.last_stamp is None
    for packet in msg:f=dec.push(packet,SOURCE,2.)
    assert f and f["raw"]==raw
    again=packed(raw,packets(raw,cfg,2,100))
    for packet in again:f=dec.push(packet,SOURCE,2.03)
    assert f is None and dec.counts['time_order']==1
    print("PASS tampered omitted luma, wrong port, old tick, stale and timeout")
    assert dec.expand.osr1_unpack(None,0,dec.grid.ctypes.data,dec.grid.size,dec.work.ctypes.data,dec.work.size)<0
    try:tx.PackedDecoder(cfg,altered(grid,3),key)
    except ValueError:pass
    else:raise RuntimeError('changed grid accepted')
    # Time complete network buffers separately from generating the stream.
    packets0=packets(raw,cfg)
    sample=packed(raw,packets0)
    t=[]
    for _ in range(10):
        a=tx.PackedInput(cfg,grid,key)
        started=time.perf_counter()
        deliver(a,sample)
        t.append((time.perf_counter()-started)*1000)
        assert a.dec.validated==1
    print("PASS per generated VGA complete frame incl test harness median ms",round(float(np.median(t)),3))

if __name__=="__main__":
    active=json.loads(ACTIVE.read_bytes())
    cfg,grid,m=profile(active["run"])
    assert m["grid"]==active["grid"] and active["epoch"]==89 and not active["metric"]
    simulate(cfg,grid,m["grid"],m["coefficients"])

