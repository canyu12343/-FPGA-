"""Measure the two page-exchange clocks and HDMI scan independently over COM9.
Only status packets are read. A passing result never certifies the physical display.
"""
import argparse
from datetime import datetime
import json
import re
import sys
import time
from pathlib import Path

ROOT=Path(__file__).resolve().parents[3]
DATA=ROOT/"board_test_kit/results_v11"
sys.path[:0]=[str(ROOT/"hardware/pds_board_vga64/hdmi_live_v15"),str(ROOT/"verification/v11_verify")]
from live_rx import Decoder


def source(bench):
    if not re.fullmatch(r"eyes_program_\d{8}_\d{6}_\d{3}",bench):raise ValueError("program directory")
    d=DATA/bench
    if d.resolve(strict=True)!=d:raise ValueError("redirected programming record")
    receipt=json.loads((d/"verified.json").read_text(encoding="utf-8-sig"))
    line=(d/"result.txt").read_text(encoding="utf-8-sig").strip().split()
    if len(line)!=3 or line[1:]!=[receipt["run"],"DONE=1"] or not receipt["internal_only"]:
        raise ValueError("download not confirmed")
    if receipt["run"].startswith("hdmi_live_"):
        return receipt["run"],30,receipt["bit_sha256"]
    if receipt.get("view")!="direct_dual_rgb565" or receipt.get("sensor_hz") not in (30,42):
        raise ValueError("unexpected diagnostic protocol")
    return receipt["run"],receipt["sensor_hz"],receipt["bit_sha256"]


def measure(rx,times,hz):
    base=rx.summary(hz)
    rows=rx.rows
    if len(times)!=len(rows):raise ValueError("timestamps")
    if len(rows)<3 or times[-1]<=times[0]:return dict(base,validated=False)
    elapsed=(times[-1]-times[0])*1e-9
    def rates(key):
        diffs=[(b[key]-a[key])&65535 for a,b in zip(rows,rows[1:])]
        return dict(total=sum(diffs),per_sec=round(sum(diffs)/elapsed,4),
                    min_per_tick=min(diffs),max_per_tick=max(diffs))
    clocks={k:rates(k) for k in ("raster","left","right")}
    sides=("left","right")
    changes=[dict(index=n,seconds=round((t-times[0])*1e-9,3),errors=r["errors"])
             for n,(t,r) in enumerate(zip(times,rows)) if not n or r["errors"]!=rows[n-1]["errors"]]
    # The elapsed clock is the PC's monotonic clock, and the check spans
    # the whole interval, not just a good suffix. Same frame can be scanned twice.
    ok=(base["internal_ok"] and len(rows)>=40 and base["steady_packets"]==len(rows)
        and all(row["errors"]==0 and row["fault"]==0 and row["cam_flags"]==63 for row in rows)
        and abs(clocks["raster"]["per_sec"]-60)<.35
        and all(abs(clocks[k]["per_sec"]-hz)<.45 for k in sides)
        and abs(clocks["left"]["total"]-clocks["right"]["total"])<=2)
    return dict(base,validated=ok,duration_s=round(elapsed,4),clocks=clocks,
                peak_transport_gap_ms=round(max(b-a for a,b in zip(times,times[1:]))/1e6,2),
                error_changes=changes,physical_panel_verified=False,depth_enabled=False)


def run(bench,seconds):
    from hdmi_uart_win import open_port
    if not 12<=seconds<=1800:raise ValueError("use 12 to 1800 seconds")
    name,hz,signature=source(bench)
    rx=Decoder()
    times=[]
    with open_port(115200) as port:
        start=time.monotonic()
        while time.monotonic()-start<seconds:
            block=port.read(96)
            now=time.monotonic_ns()
            rx.push(block)
            times.extend([now]*(len(rx.rows)-len(times)))
    result=measure(rx,times,hz)
    result.update(run=name,operator_program_record=bench,bit_sha256=signature,
                  identity_from="download_receipt",mode_read_only=True)
    dest=DATA/("duo_meter_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    dest.mkdir()
    (dest/"status.json").write_text(json.dumps(result,indent=2))
    (dest/"ticks.json").write_text(json.dumps(dict(host_ns=times,counters=rx.rows)))
    print(dest.name,json.dumps(result))
    return result["validated"]


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("bench")
    cli.add_argument("--seconds",type=int,default=60)
    args=cli.parse_args()
    raise SystemExit(0 if run(args.bench,args.seconds) else 1)
