"""Icarus regression of eye buffers, the complete 720p scan and both launch phases."""
from live_rx import Decoder, PACKET, checksum
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory


HERE = Path(__file__).resolve().parent
WORK = HERE.parents[1] / ".sim_out/v11"
LIB = Path(os.environ.get("PG200_OSS", "D:/cerc01/oss-cad-suite"))
PDS = Path(os.environ.get("PG200_PDS", "D:/PDS_2025.2/PDS_2025.2-ads"))
MODEL = (PDS.parent if PDS.name.lower() == "bin" else PDS) / (
    "arch/vendor/pango/verilog/simulation/GTP_ODDR_E1.v")


def check(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def bench(name, files, options=()):
    top = "tb_live_" + name
    env = dict(os.environ)
    env["PATH"] = os.pathsep.join([str(LIB/"bin"), str(LIB/"lib"), env["PATH"]])
    WORK.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory(dir=WORK) as folder:
        subprocess.run([LIB/"bin/iverilog.exe", "-g2012", "-s", top, *options, "-o", "tb.vvp",
                        *files, HERE/(top+".sv")], cwd=folder, env=env, check=True)
        text = subprocess.check_output([LIB/"bin/vvp.exe", "tb.vvp"], cwd=folder,
                                       env=env, text=True, timeout=1800)
    check("PASS " in text and "FATAL" not in text, top + " failed")
    print("\n".join(line for line in text.splitlines() if line.startswith("PASS ")),flush=True)
    return text


def test_live():
    bench("eye",[HERE/"live_eye_v15.v"])
    text=bench("io",[HERE/"hdmi_live_v15.v",HERE/"live_scan.v",HERE/"live_report.v",
              HERE.parent/"live_uart_dual/rtl/uart_tx_8n2.v",MODEL],["-s","GRS_INST"])
    packets=[bytes.fromhex(s[6:]) for s in text.splitlines() if s.startswith("FRAME ")]
    check(len(packets)==4 and all(len(p)==PACKET.size for p in packets),"telemetry length")
    check(all(checksum(p[:-1])==p[-1] for p in packets),"CRC")
    rx=Decoder()
    broken=bytearray(packets[1])
    broken[5]^=1
    for b in broken+b"".join(packets):
        rx.push(bytes([b]))
    check(rx.bad==1 and not rx.invalid and not rx.missing and len(rx.rows)==4,"decoder")
    for i,r in enumerate(rx.rows):
        check(r["seq"]==i and r["left"]==r["right"]==r["raster"]==20*i and
              r["mode"]==(2 if i else 0) and r["fault"]==int(i==3),"payload")
    check(not rx.summary()["internal_ok"],"damaged stream")
    rx=Decoder()
    for i in range(13):
        msg=PACKET.pack(b"\xa5\x75",1,252,51,0,90,1,10+i,
            (65522+15*i)%65536,(65532+i*15//2)%65536,7+(i*15+1)//2,0,(251+i)&255,0)
        rx.push(msg[:-1]+bytes([checksum(msg[:-1])]))
    check(rx.summary()["internal_ok"],"counter rollover")
    print("PASS UART CRC, errors, wrap and camera rates",flush=True)
    bench("scan",[HERE/"live_scan.v"])


if __name__=="__main__":
    test_live()
