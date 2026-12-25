import sys
import binascii
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'software/host_pc'))
from com9_verify_v7 import Audit,decode,FMT,FIELDS

pkt=bytes.fromhex(Path(sys.argv[1]).read_text().splitlines()[0])
r=decode(pkt)
assert r["pair_id"]==102 and r["frozen_pair"]==101 and r["dline"]==-1 and r["dt_cyc"]==-1800
assert (r["left_crc"],r["right_crc"],r["depth_crc"])==(0xa501,0x3d44,0x55bd)
a=Audit()
assert not list(a.feed(b"junk"+pkt[:15]))
assert len(list(a.feed(pkt[15:])))==1 and a.passed(1)
def modify(**values):
    fields=list(FMT.unpack(pkt))
    for k,v in values.items(): fields[FIELDS.index(k)]=v
    b=FMT.pack(*fields)[:-2]
    return b+binascii.crc_hqx(b,0xffff).to_bytes(2,"little")
list(a.feed(modify(status=0x2c)*15))
assert not a.passed()
for i in range(2,16):
    list(a.feed(modify(issued=i,completed=i)))
assert a.passed()
list(a.feed(modify(issued=16,completed=16,depth_crc=1)))
assert not a.passed() and 'crc_drift' in a.errors
list(a.feed(pkt[:-1]+bytes([pkt[-1]^1])))
assert a.bad==1
print('PASS V7 UART RTL packet and host anti-duplicate checks')

b=Audit()
for i in range(300):
    list(b.feed(modify(status=0x2c,pair_id=i+1)))
assert len(b.locked_pairs)==300 and not b.passed(pairs=300)
list(b.feed(modify(status=0x2c,pair_id=300)))
assert len(b.locked_pairs)==300
list(b.feed(modify(status=0x2c,pair_id=303)))
assert len(b.locked_pairs)==1
list(b.feed(modify(status=0x2c,pair_id=304,dt_cyc=4100)))
assert not b.locked_pairs
print("PASS 300-pair run, duplicate, gap, timestamp bound")
