from pathlib import Path
import sys,struct,binascii
lines=Path(sys.argv[1]).read_text().splitlines()
assert 'PASS DMA' in lines
packets=[bytes.fromhex(x[4:]) for x in lines if x.startswith("PKT ")]
expected_ids=(1,5) if "hold" in sys.argv else (1,4,5)
assert len(packets)==8*len(expected_ids)
for f in expected_ids:
    for y in range(2):
        vals=range(1280*y,1280*(y+1))
        q=b''.join(struct.pack('<H',k^0x503d) for k in vals)
        for t,off,expected in [(1,0,bytes(k&255 for k in vals)),(2,0,bytes(~k&255 for k in vals)),
                               (3,0,q[:1280]),(3,1280,q[1280:])]:
            p=packets.pop(0)
            assert struct.unpack('<HBBI6HBB',p[:22])==(0x5655,5,t,f,27,y,off,1280,1280,2,6,0x70)
            assert p[22:-2]==expected and binascii.crc_hqx(p[:-2],65535)==int.from_bytes(p[-2:],'little')
print('PASS DMA randomized stalls, poison, overrun, latest complete, exact datagrams',8*len(expected_ids))
