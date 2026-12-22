"""Read-only UART for the isolated MS7210 test image, never an HDMI lock test."""
import argparse
import json
import math
import struct
import time


PACKET = struct.Struct(">2s6BHHBB")
SYNC = b"\xa5\x73"
FAULT = ("none", "nack", "bus_timeout", "protocol", "echo_mismatch")


def checksum(buf):
    state = 0
    for byte in buf:
        state ^= byte
        for _ in range(8):
            state = ((state << 1) ^ (7 if state & 128 else 0)) & 255
    return state


class Monitor:
    def __init__(self):
        self.buffer = bytearray()
        self.bad = self.gaps = self.invalid = 0
        self.rows = []

    def push(self, data):
        self.buffer.extend(data)
        while len(self.buffer) >= PACKET.size:
            pos = self.buffer.find(SYNC)
            if pos < 0:
                del self.buffer[:-1]
                break
            del self.buffer[:pos]
            if len(self.buffer) < PACKET.size:
                break
            raw = self.buffer[:PACKET.size]
            _, ver, full, step, fault, echo, status, samples, raster, seq, crc = PACKET.unpack(raw)
            if crc != checksum(raw[:-1]):
                self.bad += 1
                del self.buffer[:1]
                continue
            del self.buffer[:PACKET.size]
            if (ver != 1 or full > 1 or step > 51 or fault >= len(FAULT)
                    or (step > 1 and echo != 0x5a) or (step < 51 and samples)):
                self.invalid += 1
                continue
            if self.rows and seq != (self.rows[-1]["seq"] + 1) % 256:
                self.gaps += 1
            self.rows.append(dict(seq=seq, lines=1080 if full else 720, step=step,
                                  fault=FAULT[fault], echo=echo, raw_0502=status,
                                  samples=samples, rasters=raster))

    def summary(self):
        rows = self.rows
        out = dict(packets=len(rows), crc_errors=self.bad, invalid=self.invalid,
                   discontinuities=self.gaps, screen_verified=False,
                   internal_check=False, scope="probe_image_only")
        if not rows:
            return out
        checked = [v for v in rows if v["step"] == 51 and v["fault"] == "none"]
        out["last"] = rows[-1]
        out["faults"] = sorted({v["fault"] for v in rows if v["fault"] != "none"})
        out["observed_0502"] = sorted({v["raw_0502"] for v in checked if v["samples"]})
        if len(checked) < 4:
            return out
        changes = [((b["rasters"]-a["rasters"]) % 65536,
                    (b["samples"]-a["samples"]) % 65536) for a, b in zip(checked, checked[1:])]
        out["raster_steps"] = sorted({r for r, _ in changes})
        out["poll_steps"] = sorted({n for _, n in changes})
        # Reports are 1/4 second apart. Counters must advance across every pair.
        out["internal_check"] = (not (self.gaps or self.bad or self.invalid or out["faults"])
            and len({v["lines"] for v in rows}) == 1 and rows[-1]["step"] == 51
            and all(14 <= r <= 16 and 1 <= n <= 2 for r, n in changes))
        return out


def collect(port, seconds):
    import serial
    if not math.isfinite(seconds) or not 1 <= seconds <= 90:
        raise ValueError("seconds must be in 1..90")
    receiver = Monitor()
    with serial.Serial(port, 115200, stopbits=serial.STOPBITS_TWO, timeout=.1) as device:
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            receiver.push(device.read(128))
    return receiver.summary()


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--port", required=True)
    cli.add_argument("--seconds", type=float, default=4)
    result = collect(**vars(cli.parse_args()))
    print(json.dumps(result, indent=2))
    raise SystemExit(0 if result["internal_check"] else 1)
