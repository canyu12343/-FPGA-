"""No device access. Verify bus, UART, pad timing model and both scan formats."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory
from probe_rx import PACKET, SYNC, Monitor, checksum


HERE = Path(__file__).resolve().parent
WORK = HERE.parents[2] / ".sim_out/v11"
LIB = Path(os.environ.get("PG200_OSS", "D:/cerc01/oss-cad-suite"))
PDS = Path(os.environ.get("PG200_PDS", "D:/PDS_2025.2/PDS_2025.2-ads"))
MODEL = (PDS.parent if PDS.name.lower() == "bin" else PDS) / (
    "arch/vendor/pango/verilog/simulation/GTP_ODDR_E1.v")
BUS = [HERE/"probe_bus.v", HERE.parent/"io_v8/ms7210_rom_v8.v"]
PATTERN = [HERE/"probe_pattern.v", HERE.parent/"live_uart_dual/rtl/uart_tx_8n2.v"]


def check(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def bench(name, files, options=()):
    top = "tb_probe_" + name
    env = dict(os.environ)
    env["PATH"] = os.pathsep.join([str(LIB/"bin"), str(LIB/"lib"), env["PATH"]])
    with TemporaryDirectory(dir=WORK) as folder:
        subprocess.run([LIB/"bin/iverilog.exe", "-g2012", "-s", top, *options, "-o", "tb.vvp",
                        *files, HERE/(top+".sv")], cwd=folder, env=env, check=True)
        text = subprocess.check_output([LIB/"bin/vvp.exe", "tb.vvp"], cwd=folder,
                                       env=env, text=True, timeout=1800)
    check("PASS " in text and "FATAL" not in text, top + " failed")
    print(next(line for line in text.splitlines() if line.startswith("PASS ")), flush=True)
    return text


def uart():
    text = bench("report", PATTERN)
    packets = [bytes.fromhex(s[6:]) for s in text.splitlines() if s.startswith("FRAME ")]
    check(len(packets) == 4 and all(len(p) == PACKET.size for p in packets), "wire packet size")
    damaged = bytearray(packets[1])
    damaged[5] ^= 1
    rx = Monitor()
    for octet in b"junk\xa5"+damaged+b"".join(packets):
        rx.push(bytes([octet]))
    check(rx.bad == 1 and not rx.invalid and len(rx.rows) == 4, "CRC or resync")
    for i, row in enumerate(rx.rows):
        check(row == dict(seq=i, lines=1080, step=(51 if i else 0),
                          fault=("nack" if i == 3 else "none"), echo=(0x5a if i else 0),
                          raw_0502=(0, 0xc3, 0x3c, 0x3c)[i], samples=(0, 511, 512, 512)[i],
                          rasters=15*i), "wire payload not an atomic snapshot")
    check(not rx.summary()["internal_check"], "fault accepted")

    def simulated(advance, seq_inc, step=51):
        data = Monitor()
        for i in range(9):
            raw = PACKET.pack(SYNC, 1, 0, step, 0, 0x5a, 0,
                              (65533+i) % 65536, (65510+advance*i) % 65536,
                              (250+i*seq_inc) % 256, 0)[:-1]
            data.push(raw + bytes([checksum(raw)]))
        return data.summary()

    ok = simulated(15, 1)
    check(ok["internal_check"] and not ok["screen_verified"], "counter rollover")
    check(not simulated(0, 1)["internal_check"], "stalled pixels accepted")
    check(not simulated(15, 2)["internal_check"], "packet holes accepted")
    check(not simulated(15, 1, 52)["internal_check"], "undefined phase accepted")
    check(not Monitor().summary()["internal_check"], "missing stream accepted")
    print("PASS UART protocol, CRC, resync, counter wrap and stalled scan", flush=True)


def run(quick):
    WORK.mkdir(parents=True, exist_ok=True)
    bench("bus", BUS)
    bench("pads", [MODEL, HERE/"hdmi_probe_v11.v"], ["-s", "GRS_INST"])
    uart()
    count = 1 if quick else 16

    def raster(mode):
        bench("pattern", PATTERN, ["-Ptb_probe_pattern.FULL="+str(mode),
                                   "-Ptb_probe_pattern.FRAMES="+str(count)])
    with ThreadPoolExecutor(max_workers=2) as pool:
        list(pool.map(raster, (0, 1)))


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--quick", action="store_true", help="One frame per resolution, no motion check")
    run(**vars(cli.parse_args()))
