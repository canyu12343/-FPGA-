"""Read-only display diagnostics. No camera stream, desktop control or board writes."""
import argparse
import ctypes as ct
import json
import struct
import threading
import time


def describe(paths):
    """Group alternate source routes to each physical Windows display target."""
    targets = {}
    for p in paths:
        if len(p) != 72:
            raise ValueError("unexpected DISPLAYCONFIG_PATH_INFO size")
        # wingdi.h, QueryDisplayConfig(QDC_ALL_PATHS), no virtual-mode flag.
        _, _, _, _, _, lo, hi, target, _, output, _, _, _, _, _, present, _, flags = (
            struct.unpack("<18I", p))
        key = (lo, hi, target)
        item = targets.setdefault(key, dict(technology=output, present=False, active=False))
        item["present"] |= bool(present)
        item["active"] |= bool(flags & 1)
    # OUTPUT_TECHNOLOGY_HDMI = 5. A USB-C dock may expose DisplayPort instead.
    ports = [v for v in targets.values() if v["technology"] == 5]
    others = sorted({v["technology"] for v in targets.values()
                     if v["present"] and v["technology"] not in (5, 6, 11, 13, 0x80000000)})
    return dict(hdmi_targets=len(ports), hdmi_detected=sum(p["present"] for p in ports),
                hdmi_active=sum(p["active"] for p in ports), other_external_types=others,
                scope="computer_connector_only", screen_verified=False)


def pc():
    api = ct.WinDLL("user32", use_last_error=True)
    for _ in range(3):
        paths, modes = ct.c_uint32(), ct.c_uint32()
        rc = api.GetDisplayConfigBufferSizes(1, ct.byref(paths), ct.byref(modes))
        if rc:
            raise ct.WinError(rc)
        if max(paths.value, modes.value) > 4096:
            raise ValueError("unexpected display count")
        buf = ct.create_string_buffer(72*paths.value)
        data = ct.create_string_buffer(128*modes.value)
        rc = api.QueryDisplayConfig(1, ct.byref(paths), buf, ct.byref(modes), data, None)
        if rc == 122:  # A display changed while enumerating.
            continue
        if rc:
            raise ct.WinError(rc)
        return describe(buf[i*72:(i+1)*72] for i in range(paths.value))
    raise ValueError("unstable display enumeration")


def counters(rows, errors):
    legacy = [p for p in rows if p["kind"] == "status"]
    counts = {k: sum(bool(p[k]) for p in legacy)
              for k in ("hdmi_init", "hdmi_error", "preview", "pipeline", "link_gate")}
    return dict(scope="fpga_status_only", screen_verified=False,
                status_crc=False, status_count=len(legacy), **counts,
                commit_count=sum(p["kind"] == "commit" for p in rows),
                uart_crc_errors=errors.get("crc_error", 0))


def board(port, seconds):
    from bringup import diagnostic_port, Parser, read_uart
    diagnostic_port(port)
    stop, ready = threading.Event(), threading.Event()
    packets, faults = [], []
    parser = Parser()
    worker = threading.Thread(target=read_uart, daemon=True,
                               args=(port, stop, ready, packets, parser, faults))
    worker.start()
    try:
        if ready.wait(5.) and not faults:
            time.sleep(seconds)
    finally:
        stop.set()
        worker.join(3.)
    if worker.is_alive() or faults or not ready.is_set():
        raise RuntimeError("UART unavailable: "+str(faults))
    return counters(packets, parser.counters)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--pc", action="store_true", help="query the computer display ports")
    cli.add_argument("--uart", help="read the FPGA status from the specified CP210x port")
    cli.add_argument("--seconds", type=int, choices=range(1, 31), default=3)
    opt = cli.parse_args()
    if not (opt.pc or opt.uart):
        cli.error("select --pc or --uart COM9")
    if opt.pc:
        print(json.dumps(pc()), flush=True)
    if opt.uart:
        print(json.dumps(board(opt.uart, opt.seconds)), flush=True)
