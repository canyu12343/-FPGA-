"""Simultaneous HDMI counter and paired UART witness. Status opcode 0 only.

The only output is a set of scalar counters and exposure IDs, not an image.
Counters reflect the FPGA raster generator, not the portable display.
"""
from collections import Counter
from secrets import randbelow
from threading import Event, Thread
import time
from types import SimpleNamespace

from dev_roll import require, read, save
from dev_pixels import RESULTS, sha
import raster_meter as meter


class Watch:
    def __init__(self):
        self.bus, self.rows = meter.Bus(), []
        self.stop, self.ready = Event(), Event()
        self.failure = None

    def _loop(self):
        from hdmi_uart_win import open_port
        nonce = randbelow(65536)
        with open_port(921600) as port:
            while True:
                first = time.perf_counter()
                reply = self.bus.query(port, (nonce+len(self.rows))&65535)
                self.rows.append(dict(reply, entered=first, finished=time.perf_counter()))
                self.ready.set()
                if self.stop.is_set():
                    break
                while time.perf_counter()-first < 1.:
                    self.bus.push(port.read(128))

    def _read(self):
        try:
            self._loop()
        except Exception as err:
            self.failure = type(err).__name__+": "+str(err)[:120]
            self.ready.set()

    def __enter__(self):
        self.worker = Thread(target=self._read, daemon=True, name="COM9 status only")
        self.worker.start()
        if not self.ready.wait(15) or self.failure:
            self.stop.set()
            self.worker.join(5)
            raise RuntimeError(self.failure or "missing first status")
        return self

    def __exit__(self, *exc):
        self.stop.set()
        self.worker.join(5)
        if not exc[0]:
            require(not self.worker.is_alive() and not self.failure, self.failure or "late COM9")

    def seal(self, station, browser):
        return save("panel", dict(station=station, browser=browser, start=sha(RESULTS/station/"start.json"),
                    samples=self.rows, c1=self.bus.c1, d1=self.bus.d1, counts=dict(self.bus.cnt),
                    images=False, verified_monitor=False))


def load(name, station, browser):
    item = read(name)
    require(item["station"] == station and item["browser"] == browser and
            item["start"] == sha(RESULTS/station/"start.json") and not item["images"]
            and not item["verified_monitor"], "raster session mismatch")
    bus = SimpleNamespace(c1=item["c1"],d1=item["d1"],cnt=Counter(item["counts"]))
    counters = meter.summarize(item["samples"], bus, 42)
    both = set(bus.c1) & set(bus.d1)
    return (item["samples"], counters, both)


def compare(witness, start, end, received, painted):
    rows, result, both = witness
    require(rows[0]["finished"] <= start < end <= rows[-1]["entered"] and
            all(a["entered"]<=a["finished"]<=b["entered"] for a,b in zip(rows,rows[1:])),
            "UART did not cover this browser window")
    rx = {r[1] for r in received if start<=r[0]<end}
    # The first draw may be from a receipt just before the common window.
    missing = (set(painted)|rx)-both
    return dict(seconds=result["host_elapsed_s"], scan_hz=result["raster_hz_host"],
                preview_hz=result["preview_hz_host"], counts=result["deltas"],
                internal_ok=result["internal_ok"], issues=result["errors"],
                c1_d1=len(both), browser_matches=len(set(painted)&both), rx_matches=len(rx&both),
                missing=len(missing), all_match=result["internal_ok"] and not missing,
                screen_verified=False)
