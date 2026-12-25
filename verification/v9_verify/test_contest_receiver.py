"""Cross-check raw and rectified rasters from the pin-level OSC9 unit test."""
import struct,sys,zlib
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/"software/host_pc"))
import udp_contest_v9 as protocol
import numpy as np

DEFAULT=ROOT/".sim_out/v9/tb_contest_packet_v9_20261220_145654_740841/osc9.bin"
P=protocol.Profile(64,24,0x4310fe55,0x107,True)
PEER=protocol.SOURCE


def packets(data):
    assert data and len(data)%1494==0
    for offset in range(0,len(data),1494):
        f=data[offset:offset+1494]
        assert f[:8]==b"\x55"*7+b"\xd5" and f[8:22]==b"\xff"*6+bytes.fromhex("024f535600020800")
        assert zlib.crc32(f[8:-4])==int.from_bytes(f[-4:],"little")
        ip=struct.unpack(">10H",f[22:42])
        assert ip[:5]==(0x4500,1468,0,0x4000,0x4011) and ip[6:]==(0xc0a8,0x4d02,65535,65535)
        assert (sum(ip)&65535)+(sum(ip)>>16)==65535
        assert struct.unpack(">4H",f[42:50])==(52010,52010,1448,0)
        yield f[50:-4]


def change(p,i,b):return p[:i]+b+p[i+len(b):]


def check(path=DEFAULT):
    seqs={}
    for p in packets(path.read_bytes()):
        seq=int.from_bytes(p[4:8],"big")
        seqs.setdefault(seq,[]).append(p)
    assert {x:len(y) for x,y in seqs.items()}=={0xfffffffe:8,0xffffffff:7,1:8,3:8,4:8,5:7,6:8}
    rx=protocol.Decoder(P)
    ok=[]
    now=0
    for seq,pp in seqs.items():
        for p in reversed(pp):
            now+=.0004
            f=rx.push(p,PEER,now)
            if not f:continue
            assert f["frame_id"]==seq and f["flags"]==31
            ok.append(seq)
            info=f["certificate"]
            assert (info["dt_cyc"],info["line_l"],info["line_r"])==(-500,1828,1829)
            assert (info["loc_ticks"],info["alert_ticks"],info["commit_ticks"])==(3309,3401,3630)
            assert info["found"] and (info["x_mm"],info["y_mm"],info["z_mm"])==(-10,19,420)
            assert info["global_alert"]=={3:3,4:0}.get(seq,2)
            assert info["sectors"]==([0]*5 if seq in (3,4) else [1,0,2,0,0])
            raw=np.arange(1536,dtype=np.int64).reshape(24,64)
            x=raw%64
            q=np.where((raw%17==0)|(seq==3),65535,(128 if seq==4 else
                       np.where(x<12,896,np.where((x>=26)&(x<38),1536,320))))
            for key,want in (("raw_left",(raw+seq)&255),("raw_right",(raw*13+seq)&255),
                             ("left",(raw*11-seq)&255),("right",(raw*5+seq)&255),("disp_q",q),
                             ("conf",np.where(raw%23==0,0x12,0x02))):
                assert np.array_equal(f[key],want) and not f[key].flags.writeable,key
    assert ok==[0xfffffffe,1,3,4,6] and rx.counts["complete"]==5 and rx.counts["incomplete"]==2
    assert rx.counts["missing"]==2
    full=seqs[1]
    def reject(tag,frames,peer=PEER):
        d=protocol.Decoder(P)
        for j,msg in enumerate(frames):
            assert d.push(msg,peer,j*.0001) is None
        assert d.counts[tag] and not d.counts["complete"],(tag,d.counts)
    reject("foreign",full,("127.0.0.1",52010))
    reject("crc",[change(full[0],111,b"\x81")]+full[1:])
    reject("metadata",[change(full[0],20,b"\x00\x03")])
    reject("metadata",[change(full[0],32,b"\x01")])
    reject("metadata",[change(full[0],16,b"\x00\x00\x00\x00")])
    reject("conflict",[full[0],change(full[0],200,b"\x51")])
    for offset,b,key in ((40,struct.pack(">i",1829),"phase"),(48,b"\0"*4,"timestamp"),
                         (56,b"\0"*4,"point_count"),(64,b"\0\0","nearest"),
                         (76,b"\xff\xff","ccl_range")):
        reject(key,full[:-1]+[change(full[-1],offset,b)])
    d=protocol.Decoder(P)
    for p in full[:-1]:assert d.push(p,PEER,0) is None
    d.expire(.18)
    assert d.counts["timeout"]==1 and d.push(full[-1],PEER,.19) is None
    print("PASS 54 FCS + IPv4, 5 complete OSC9 frames, 7680 exact tuples, 2 cancelled prefixes and fault gates")


if __name__=="__main__":check()
