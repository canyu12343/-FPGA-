import sys, zlib
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/"software/host_pc"))
from udp_cam_v8 import Frames
raw=Path(sys.argv[1]).read_bytes()
assert len(raw)==648000
rx=Frames()
for i in range(480):
    packet=raw[1350*i:1350*(i+1)]
    assert packet[:8]==b"\x55"*7+b"\xd5"
    assert zlib.crc32(packet[8:-4])==int.from_bytes(packet[-4:],"little")
    result=rx.push(packet[50:-4])
assert result and result[0]==2
def luma(rgb):
    r=(rgb>>11)&31
    g=(rgb>>5)&63
    b=rgb&31
    return (r*8+(r>>2)+2*(g*4+(g>>4))+b*8+(b>>2))//4
for i,pixel in enumerate(result[1]):
    y,x=divmod(i//2,640)
    value=x*71+y*179 if i%2==0 else x*11+y*557+765
    assert pixel==luma(value),(i,y,x,pixel,luma(value))
print("PASS 614400 independent luminance bytes, paired order and 480 wire FCS")

