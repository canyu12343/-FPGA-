"""Independent frame parser & fault injection for the OSV9 MAC."""
import argparse,hashlib,struct,sys,zlib,site
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
from udp_depth_v9 import SOURCE,HEAD,Decoder,Profile


def packets(data):
    assert data and len(data)%1366==0
    for i in range(0,len(data),1366):
        wire=data[i:i+1366]
        assert wire[:8]==b"\x55"*7+b"\xd5" and wire[8:14]==bytes([255])*6
        assert wire[14:22].hex()=="024f535600020800"
        assert zlib.crc32(wire[8:-4])==int.from_bytes(wire[-4:],"little"),"FCS"
        ip=wire[22:42]
        total=sum(struct.unpack(">10H",ip))
        while total>65535:total=(total>>16)+(total&65535)
        assert total==65535 and ip[:4]==bytes.fromhex("4500053c") and ip[6:10]==bytes.fromhex("40004011")
        assert ip[-8:]==bytes.fromhex("c0a84d02ffffffff")
        assert struct.unpack(">4H",wire[42:50])==(52009,52009,1320,0)
        yield wire[50:-4]


def check(path):
    chunks=list(packets(path.read_bytes()))
    profile=Profile(64,16,0x4310fe55,0x107,True)
    dec=Decoder(profile)
    frames=[]
    for i,c in enumerate(chunks):
        frame=dec.push(c,SOURCE,i*.001)
        if frame:frames.append(frame)
    assert [x["frame_id"] for x in frames]==[0xfffffffe,1,3]
    assert dec.counts["incomplete"]==1 and dec.counts["missing"]==2
    for v in frames:
        fid=v["frame_id"]
        k=np.arange(1024,dtype=np.int64).reshape(16,64)
        assert v["dline"]==-2 and v["flags"]&0x1e==0x1e
        assert np.array_equal(v["disp_q"],np.where(k%17,5*k,65535))
        assert np.array_equal(v["left"],(k+fid)&255) and np.array_equal(v["right"],(k*13+fid)&255)
        assert np.array_equal(v["conf"],(k^fid)&255)
    a,b,c,d=chunks[:4]
    for test,reason in [([a,b,c,d[:-1]],"size"),([a,b,c,d[:-1]+bytes([d[-1]^1])],"crc"),
                        ([a,b,b[:-1]+bytes([b[-1]^1]),c,d],"conflict"),
                        ([a,b,c,d[:24]+b"\0"*4+d[28:]],"crc"),
                        ([a,b,c,d[:28]+bytes([d[28]&254])+d[29:]],"metadata"),
                        ([a,c,d],"timeout"),([a,b,c],"timeout")]:
        dec=Decoder(profile)
        assert not any(dec.push(packet,SOURCE,j*.005) for j,packet in enumerate(test))
        dec.expire(.4)
        assert dec.counts[reason],(reason,dec.counts)
    dec=Decoder(profile)
    for x in (d,d,c,b):assert not dec.push(x,SOURCE,.1)
    assert dec.push(a,SOURCE,.11) and dec.counts["duplicate"]==1
    dec=Decoder(Profile(64,16))
    for x in chunks:assert not dec.push(x,SOURCE,.12)
    assert dec.counts["metadata"]==15
    print("PASS 15 Ethernet FCS, IP, UDP, 3072 full pixel tuples, application CRC, abort, corruption and loss")


if __name__=="__main__":
    p=argparse.ArgumentParser()
    p.add_argument("file",type=Path)
    check(p.parse_args().file)
