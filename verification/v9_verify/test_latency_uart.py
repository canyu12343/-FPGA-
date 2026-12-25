"""Check wire timing witness against Python's independent CCITT and packet decoder."""
import struct,binascii,re
from pathlib import Path
from test_depth_queue import run,BENCH,ROOT

def packed(i,token,t):
    raw=struct.pack("<HHHII",0x3aa5,i&65535,i>>16,token,t)
    return raw+struct.pack("<H",binascii.crc_hqx(raw,0xffff))

def stimuli():
    items=[(0xffffffff,0xfff30001),(7,16),(7,16),(7,17),(8,0x22),(12,0x33),
           (13,0xff000000),(14,0x55),(19,0x66)]
    a=[packed(k,0x4a2e5a00+n,t) for n,(k,t) in enumerate(items)]
    a[2]=a[2][:-1]+bytes([a[2][-1]^1])
    return a

def prepare(folder):
    (folder/"rx.hex").write_text("".join(f"{v:02x}\n" for v in b"".join(stimuli())))

def check(folder):
    stream=(folder/"reply.bin").read_bytes()
    records=[]
    stamps=dict((int(i),int(t)) for i,t in re.findall("ACCEPT (\\d+) (\\d+)",(folder/"run.log").read_text()))
    while stream:
        assert stream[0]==165 and stream[1] in (57,59)
        k=20 if stream[1]==57 else 24
        records.append(stream[:k]);stream=stream[k:]
    echoes=[x for x in records if x[1]==59]
    reports=[x for x in records if x[1]==57]
    assert reports==[b"\xa5\x39"+bytes(range(2,20))]*2 and len(echoes)==4
    for n,row in zip((0,1,5,7),echoes):
        assert row[2:14]==stimuli()[n][2:14]
        assert struct.unpack("<H",row[-2:])[0]==binascii.crc_hqx(row[:-2],65535)
        key=int.from_bytes(row[2:6],"little")
        t=int.from_bytes(row[14:22],"little")
        assert t==stamps[key] and 2**32<t<2**32+200000
    print("PASS exact legacy and echo serial bytes, validated arrival times and CRC")

def main():
    top="tb_latency_uart_v9"
    p=ROOT/"hardware/pds_board_vga64"
    d=run(top,[BENCH/(top+".sv"),p/"contest_live_v9/latency_uart_v9.v",p/"live_uart_dual/rtl/uart_tx_8n2.v"],
        [Path(__file__),BENCH/"test_depth_queue.py"],init=prepare)
    check(d)
    (d/"status.txt").write_text("PASS\n")

if __name__=="__main__":main()
