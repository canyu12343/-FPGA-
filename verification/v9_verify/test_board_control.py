"""Control-bus tests distinct from the video bench's peripheral stubs."""
from pathlib import Path
import re,sys
from test_depth_queue import ROOT,BENCH,run
IO=ROOT/"hardware/pds_board_vga64/io_v8"
VENDOR=next(ROOT.glob("05_*"))/"hdmi_out/hdmi/ms7210_ctl.v"

def reference(d):
    text=VENDOR.read_text(encoding="ascii",errors="ignore")
    assert re.search(r"assign\s+device_id\s*=\s*8'hB2",text)
    v=re.findall(r"6'd(\d+)\s*:\s*cmd_data\s*=\s*\{16'h([\da-f]{4}),8'h([\da-f]{2})",text,re.I)
    assert len(v)==49 and [int(a) for a,b,c in v]==list(range(49)),len(v)
    (d/"vendor.hex").write_text("".join("b2"+b[2:]+b[:2]+c+"\n" for a,b,c in v),encoding="ascii")

def run_test(top,rtl,token,extra=(),init=None):
    d=run(top,[BENCH/(top+".sv")]+[IO/k for k in rtl],[Path(__file__),BENCH/"test_depth_queue.py",*extra],init=init)
    assert token in (d/"run.log").read_text()
    (d/"status.txt").write_text("PASS\n")

if __name__=="__main__":
    if "--phy" not in sys.argv:
        run_test("tb_hdmi_control_v9",["ms7210_v8.v","ms7210_rom_v8.v"],"PASS HDMI",[VENDOR],reference)
    if "--hdmi" not in sys.argv:
        run_test("tb_mdio_control_v9",["phy_v8.v"],"PASS MDIO")
