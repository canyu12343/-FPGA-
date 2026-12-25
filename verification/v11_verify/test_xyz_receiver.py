"""In-memory checks. Never reads sensor pictures or binds a UDP socket."""
import time
import zlib
from portable_e99 import xyz,address,verify,check,sha,argparse
from geometry_v11.quality import metric_wire as fast
from geometry_v10 import metric_input_v10 as mi
import udp_contest_v9 as wire
import numpy as np


def sample(geom,seq,code=None):
    data=np.zeros((480,640),wire.DTYPE)
    # All four luma channels are zero, including both remap margins.
    gen=np.random.default_rng(seq)
    q=data["disp_q"]
    c=data["conf"]
    q[:]=gen.integers(0,6144,q.shape,dtype=np.uint16) if code is None else code
    c[:]=gen.integers(0,256,q.shape,dtype=np.uint8)
    raw=data.tobytes()
    yes=(q>0)&(q<6144)
    trusted=yes&((c&18)==2)
    j=np.argmax(q*trusted)
    view=geom.wire
    points=xyz.reference(q,c,view.constants).tobytes()
    cert=wire.CERT.pack(900000*seq,0,1828,1828,820000,800000,int((~yes).sum()),
        int((~trusted).sum()),int((q*trusted).ravel()[j]),j%640,j//640,
        0xc000,0,0,0,0,0,0,0,900000)
    packets=[]
    crc=zlib.crc32(raw)
    for k in range(1600):
        last=k==1599
        h=wire.HEAD.pack(b"OSC9",seq,k,1600,640,480,view.calib_id,view.epoch,0,crc if last else 0,
                         view.flags|int(last),6,7,2)
        payload=cert if last else points[64*k:64*(k+1)]
        packets.append(h+payload+raw[k*1344:(k+1)*1344])
    return packets,raw,points


def replace(p,index,mask=1):
    return p[:index]+bytes([p[index]^mask])+p[index+1:]


def submit(rx,packets,now,step=117,peer=1):
    # Variable independent batch boundaries.
    for i in range(0,len(packets),step):
        pieces=packets[i:i+step]
        for j,p in enumerate(pieces):
            k=j*mi.STRIDE
            mi.HEADER.pack_into(rx.raw,k,now+(j+i)*.000019,len(p),peer)
            rx.raw[k+16:k+16+len(p)]=p
        rx.accept(len(pieces))


def run(name):
    _,geom,grid=verify(name,*address())
    fast.build()
    def new():
        return fast.Source(geom.wire,grid,sha(grid))
    count=0
    for index,code in enumerate((0,127,128,6143,65535,None)):
        seq=index+4
        packets,raw,pts=sample(geom,seq,code)
        decoder=xyz.TrialDecoder(geom.wire)
        rows=[]
        for k,b in enumerate(packets):
            f=decoder.push(b,wire.SOURCE,5.+k*.00002)
            if f is not None:rows.append(f)
        check(len(rows)==1 and rows[0]["raw"]==raw and rows[0]["xyz8"]==pts,"oracle")
        for batch in (1,7,131,256):
            rx=new()
            submit(rx,packets,5.,batch)
            check(rx.dec.validated==1 and len(rx.ring)==1 and rx.ring[-1]["xyz8"]==pts and
                  rx.ring[-1]["raw"]==raw and rx.dec.counts=={"complete":1},"ordered")
            geom.identity(rx.ring[-1])
            count+=1
    for kind in ("terminal_first","reorder","duplicate","foreign"):
        rx=new()
        seq=list(packets)
        if kind=="terminal_first":seq=[seq[-1]]+seq[:-1]
        if kind=="reorder":
            np.random.default_rng(1).shuffle(seq)
        if kind=="duplicate":seq.insert(750,seq[747])
        if kind=="foreign":
            submit(rx,[replace(seq[0],32)],2.,peer=0)
        submit(rx,seq,6.)
        check(rx.dec.validated==1 and rx.ring[-1]["xyz8"]==pts and rx.ring[-1]["raw"]==raw,kind)
        count+=1
    bad=0
    labels=[("cloud",i) for i in range(32,96)]+[("header",k) for k in (0,8,10,12,14,16,20,24,28,29,31)]
    labels+=[(k,32) for k in ("empty","conflict","crc","short","partial","terminal","raw_dupe","raw_only")]
    follow,body,xyz_next=sample(geom,10)
    for kind,k in labels:
        rx=new()
        seq=list(packets)
        if kind=="conflict":seq.insert(302,replace(seq[301],k))
        elif kind=="raw_dupe":seq.insert(302,replace(seq[301],97))
        elif kind=="empty":seq[301]=seq[301][:32]+wire.ZERO+seq[301][96:]
        elif kind=="crc":seq[-1]=replace(seq[-1],24)
        elif kind=="short":seq[301]=seq[301][:-1]
        elif kind=="partial":del seq[301]
        elif kind=="terminal":seq[-1]=replace(seq[-1],56)
        elif kind=="raw_only":seq[301]=replace(seq[301],201)
        else:seq[301]=replace(seq[301],k)
        submit(rx,seq,6.)
        check(not rx.dec.validated and not rx.ring,(kind,k))
        submit(rx,follow,6.04)
        check(rx.dec.validated==1 and rx.dec.generation>0 and rx.ring[-1]["xyz8"]==xyz_next
              and rx.ring[-1]["raw"]==body,("recovery",kind,k))
        bad+=1
    print("PASS verified",count,"rejected and recovered",bad,"native spans",rx.fast_count)
    return geom,grid,packets,pts


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    cli.add_argument("run")
    run(cli.parse_args().run)
