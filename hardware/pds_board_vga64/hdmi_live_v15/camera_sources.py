"""Reproduce the proven SCCB and camera RTL from Git without a private station."""
from pathlib import Path
import re
import sys

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[2]
sys.path[:0]=[str(ROOT/"verification/v10_verify"),str(ROOT/"verification/v11_verify")]
from camera_overlay import encode, init, read
from sccb_turnaround import turnaround


def sources():
    src=HERE.parent/"live_uart_dual/rtl"
    sccb=(src/"i2c_master.v").read_bytes().replace(b"\r\n",b"\n")
    yield "i2c_master.v",turnaround(sccb)
    yield "ov5640_dual_init_sync.v",encode(init(read(src/"ov5640_dual_init_sync.v"))).replace(b"\r\n",b"\n")


def stage(folder):
    path=Path(folder).resolve(strict=True)
    if (path.name!="src" or path.parents[1]!=ROOT/".sim_out/v11"
            or not re.fullmatch(r"hdmi_live_\d{8}_\d{6}_\d{6}",path.parent.name)
            or any(path.iterdir())):
        raise ValueError("expected a new standalone build")
    for name,raw in sources():
        with (path/name).open("xb") as out:
            out.write(raw)


if __name__=="__main__":stage(sys.argv[1])
