import sys,struct,zlib
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
from udp_cam_v8 import Frames, SOURCE, PORT
from socket import inet_ntoa
raw=Path(sys.argv[1]).read_bytes()
assert len(raw)==1350*960
for mode in (0,1):
    rx=Frames(mode)
    rows=[]
    for i in range(480):
        pos=(480*mode+i)*1350
        f=raw[pos:pos+1350]
        assert f[:8]==b"\x55"*7+b"\xd5"
        assert zlib.crc32(f[8:-4])==int.from_bytes(f[-4:],"little")
        assert f[8:14]==b"\xff"*6 and f[20:22]==b"\x08\x00"
        ip=f[22:42]
        assert sum(struct.unpack("!10H",ip))%65535==0
        assert ip[9]==17 and inet_ntoa(ip[12:16])==SOURCE and ip[16:]==b"\xff"*4
        assert int.from_bytes(ip[2:4],"big")==len(f)-26
        assert struct.unpack("!4H",f[42:50])==(PORT,PORT,1304,0)
        rows.append(f[50:-4])
    for y in reversed(range(480)):
        result=rx.push(rows[y])
    assert result and result[0]==0x11223344
    if not mode:
        assert result[1][::2]==bytes(range(256))*1200
        assert result[1][1::2]==bytes(reversed(range(256)))*1200
    assert rx.push(rows[1]) is None and rx.counts["duplicates"]==1
    rx=Frames(mode)
    for i,row in enumerate(rows):
        if i!=17: assert rx.push(row) is None
    assert rx.push(rows[1][:4]+bytes.fromhex('11223345')+rows[1][8:]) is None
    assert rx.counts["lost_rows"]==1 and rx.push(rows[17]) is None
    assert Frames(not mode).push(rows[0]) is None
print("PASS Ethernet FCS, IPv4 checksum, UDP length, 960 datagrams, both eyes, loss, order, test isolation")

