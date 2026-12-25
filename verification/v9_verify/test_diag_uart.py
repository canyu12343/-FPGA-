"""Pin-level diagnostic stream and receiver test. Never opens a COM port."""
import sys,binascii
from pathlib import Path
from test_depth_queue import ROOT,BENCH,run
sys.path.insert(0,str(ROOT/"software/host_pc"))
import com9_verify_v9 as receiver
BOARD=ROOT/"hardware/pds_board_vga64/sync_v9"


def parse(wire):
    audit=receiver.Audit()
    for k in range(0,len(wire),17):
        list(audit.feed(wire[k:k+17]))
    return audit.summary()


def patched(packet,k,data):
    tmp=bytearray(packet)
    tmp[k:k+len(data)]=data
    tmp[-2:]=binascii.crc_hqx(tmp[:-2],65535).to_bytes(2,"little")
    return bytes(tmp)


def check_receiver(normal,wire,n):
    good=b"".join(normal)
    s=parse(good)
    assert s["consecutive_locked"]==n and s["replays"]==15 and s["heartbeats"]==1
    assert s["passed"]==(n>=300) and not s["errors"] and s["bad"]==0,s
    bad=parse(wire)
    assert not bad["passed"] and "tx_overflow" in bad["errors"]
    if n<300:return
    for k,off,data,expected in [(6,50,b"\x00","frozen_change"),
                                (2,12,(801).to_bytes(4,"little"),"lost_lock"),
                                (6,48,(19199).to_bytes(2,"little"),"bad_replay"),
                                (1,7,b"\x3c","vts_fault"),
                                (29,22,b"\x04","stale_pair")]:
        p=normal.copy()
        p[k]=patched(p[k],off,data)
        b=parse(b"".join(p))
        assert not b["passed"] and expected in b["errors"],(k,b)
    assert "pair_id_gap" in parse(b"".join(normal[:40]+normal[41:]))["errors"]
    assert "replay_sequence" in parse(b"".join(normal[:6]+normal[7:]))["errors"]
    assert parse(good[:120]+b"\x00"+good[121:])["bad"]==1
    assert not parse(good.replace(receiver.MAGIC,b"\xaa\x55\xd6\x02"))["passed"]
    print("PASS diagnostic receiver: wrap, CRC, v7 exclusion, lock, loss, replay and overflow")


def test():
    top="tb_diag_uart_v9"
    paths=[ROOT/"hardware/pds_board_vga64/live_uart_dual/rtl/uart_tx_8n2.v",ROOT/"hardware/fpga_sys/crc16_ccitt.v",
           BOARD/"diag_uart_v9.v",BENCH/(top+".sv")]
    for div,n in [(3,305),(29,21)]:
        folder=run(top,paths,[Path(__file__),BENCH/"test_depth_queue.py",Path(receiver.__file__),
                              ROOT/"software/host_pc/com9_verify_v7.py", ROOT/"software/host_pc/serial_win32.py"],
                   [f"-P{top}.DIV={div}",f"-P{top}.N={n}"])
        b=(folder/"packets.bin").read_bytes()
        assert len(b)==(n+12)*58
        packets=[b[i:i+58] for i in range(0,len(b),58)]
        assert all(p[:5]==b"\xaa\x55\xd6\x03\x3a" and binascii.crc_hqx(p[:-2],65535)==int.from_bytes(p[-2:],"little") for p in packets)
        normal=packets[:-4]
        ids=[int.from_bytes(p[8:12],"little") for p in normal if p[6]&64]
        assert ids==[(0xfffffffb+i)&0xffffffff for i in range(n)]
        assert sum(bool(p[7]&128) for p in normal)==15
        assert sum(bool(p[7]&128 and p[6]&64) for p in normal)==8
        assert not any(p[6]&128 for p in normal)
        assert packets[-4][6]==0x60 and packets[-3][6]==packets[-2][6]==0xe0 and packets[-1][6]==0xa0
        check_receiver(normal,b,n)
        (folder/"status.txt").write_text("PASS\n")


if __name__=="__main__":test()
