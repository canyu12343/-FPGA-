"""Pass a complete serial request through the actual UART for all ticket collisions."""
from pathlib import Path
import test_latency_uart as legacy
from test_depth_queue import run,BENCH,ROOT
BOARD=ROOT/"hardware/pds_board_vga64"
RTL=BOARD/"contest_live_v9/latency_uart_v9.v"


def prepare(folder):
    rows=[(4,0x7000),(5,0xfffff000),(6,0xf000),(7,0xff000000),
          (8,0xf8000),(9,0xf9000),(10,0xfa000),(11,0xfb000),(12,0xfc000),(16,0xfd000)]
    data=b"".join(legacy.packed(i,0x31415900+i,t) for i,t in rows)
    (folder/"slot.hex").write_text("".join(f"{v:02x}\n" for v in data))


def regression(rtl=RTL,slots=True):
    top="tb_latency_slots_v9" if slots else "tb_latency_uart_v9"
    d=run(top,[BENCH/(top+".sv"),rtl,BOARD/"live_uart_dual/rtl/uart_tx_8n2.v"],
          [Path(__file__),BENCH/"test_depth_queue.py",BENCH/"test_latency_uart.py"],
          init=prepare if slots else legacy.prepare)
    if not slots:legacy.check(d)
    (d/"status.txt").write_text("PASS\n")


if __name__=="__main__":regression()
