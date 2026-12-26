"""Eight distinct, consecutive E99 frames per disjoint trial, aggregated in RAM.

No image, point, ROI, calibration, ISP settings or candidate model is saved.
This measures repeatability conditional on supported pixels, not accuracy.
"""
import argparse
from collections import Counter
from pathlib import Path
from hashlib import sha256
import threading
import time
import zlib

from dev_roll import np, require, save
from geometry_v11 import burst, measure, support_profile
from geometry_v11.studio import cadence
import udp_contest_v9 as wire


class Tap:
    def __init__(self):
        self.armed = False
        self.window = []
        self.ready = threading.Event()
        self.lock = threading.Lock()
        self.breaks = 0
        self.view = None

    def arm(self):
        with self.lock:
            require(not self.window and not self.armed, "outstanding frame window")
            self.ready.clear()
            self.armed = True

    def __call__(self, f):
        with self.lock:
            if not self.armed:
                return
            # Called synchronously on the validated delivery thread.
            # The publisher's frames are immutable, add the relay generation
            # to a private shallow descriptor only.
            f = dict(f, rx_epoch=self.view.epoch)
            if self.window:
                earlier = self.window[-1]
                if (((f["frame_id"]-earlier["frame_id"]) & 0xffffffff) != 1
                        or f["generation"] != earlier["generation"]
                        or f["rx_epoch"] != earlier["rx_epoch"]):
                    self.window.clear()
                    self.breaks += 1
            self.window.append(f)
            if len(self.window) == 8:
                self.armed = False
                self.ready.set()

    def take(self):
        with self.lock:
            require(self.ready.is_set() and len(self.window) == 8, "window not ready")
            rows, self.window = self.window, []
            return rows


def compare_halves(a):
    # Same unmodified centre samples as the live eye guard. Contrast the
    # *two estimates* in digital counts, not the absolute error to truth.
    x = a.astype("f")
    def rms(d):
        return float(np.sqrt(np.mean(d*d, dtype="f8")))
    single = rms(x[:4]-x[4:])
    halves = rms(x[:4].mean(0)-x[4:].mean(0))
    return float(x.mean()), single, halves


def summary(frames, geom):
    cadence.order(frames, geom)
    require(len({f["crc32"] for f in frames}) == 8, "repeated_frame")
    for f in frames:
        require(abs(f["certificate"]["skew_lines"]) <= 1., "skew")
        require(zlib.crc32(f["raw"]) == f["crc32"], "payload")
        support_profile.verify_support(f["disp_q"], f["conf"])
    for field in ("raw_left", "raw_right"):
        require(len({zlib.crc32(f[field].tobytes()) for f in frames}) == 8, "repeated_eye")
    labels = [cadence.weak_eye(*measure.describe(f)["luma"]) for f in frames]
    motion = burst.check([(f["raw_left"].copy(), f["raw_right"].copy()) for f in frames])
    data = dict(weak_left=sum(x & 1 for x in labels), weak_right=sum(x >> 1 for x in labels),
                weak_both=labels.count(3), score=motion, stationary=motion<=1.)
    region = (slice(48,432,4), slice(64,576,4))
    for side in ("left", "right"):
        raw = np.stack([f["raw_"+side][region] for f in frames])
        luma, single, halves = compare_halves(raw)
        data.update({side+"_mean": luma, side+"_near_black_pct": 100*float(np.mean(raw < 16)),
                     side+"_pair_rms": single, side+"_four_rms": halves})
    # Only compare pixels with valid support in *every* exposure. No hole
    # filling, extrapolation or nearest-pixel selection. Report coverage too.
    q = np.stack([f["disp_q"][region] for f in frames])
    c = np.stack([f["conf"][region] for f in frames])
    reliable = wire.reliable(q, c)
    for name, keep in (("native", reliable), ("axial", reliable & ((c&1) != 0))):
        full = np.all(keep, axis=0)
        checked = int(np.count_nonzero(full))
        data[name+"_sample_pct"] = float(keep.mean())*100
        data[name+"_common_pct"] = float(full.mean())*100
        data[name+"_common_pixels"] = checked
        if motion <= 1. and checked:
            d = q[:,full].astype("f")/64.
            first, last = d[:4], d[4:]
            # Median pairwise gaps per pixel and gap of two half medians.
            gap = np.median(np.abs(first-last), axis=0)
            diff = np.abs(np.median(first, axis=0)-np.median(last, axis=0))
            data[name+"_pair_gap_px_p50"] = float(np.median(gap))
            data[name+"_four_gap_px_p50"] = float(np.median(diff))
            data[name+"_four_gap_px_p95"] = float(np.percentile(diff,95))
    return data


def run(proof, groups, deadline):
    from prove_live import session, cloud_input
    from selection import data, current_trial
    require(1 <= groups <= 60 and 5 <= deadline <= 180, "bounded observation")
    current_trial(data(proof))
    info, geom, grid = session(proof)
    tap = Tap()
    samples, faults = [], Counter()
    with cloud_input.live(geom, grid, reader="iocp", transport=info["transport"], on_frame=tap) as rx:
        tap.view = rx
        stop = time.perf_counter()+deadline
        while not rx.closed and time.perf_counter() < stop and len(samples) < groups:
            tap.arm()
            while not tap.ready.wait(.05) and not rx.closed and time.perf_counter() < stop:
                rx.drain()
            if not tap.ready.is_set():
                break
            rx.drain()
            try:
                samples.append(summary(tap.take(), geom))
            except ValueError as e:
                reason = str(e)
                if reason not in ("repeated_eye", "repeated_frame", "skew", "discontinuity"):
                    raise
                faults[reason] += 1
    tap.window.clear()
    tap.view = None
    require(not rx.failure, "receiver failure")
    current_trial(data(proof))
    require(bool(samples), "no complete windows")
    stable = [s for s in samples if s["stationary"]]
    def pool(rows):
        if not rows:
            return {}
        keys = sorted(set().union(*(r.keys() for r in rows))-{"stationary"})
        result = {}
        for k in keys:
            values = [r[k] for r in rows if k in r]
            result[k] = [len(values), round(float(np.median(values)),5)]
        return result
    result = dict(window_count=len(samples), target=groups, stationary=len(stable), resets=tap.breaks,
                  weak_both_frames=sum(s["weak_both"] for s in samples), faults=dict(faults),
                  observed=pool(samples), stable=pool(stable), transport=info["transport"],
                  reader_proof=proof, area=12288, synthetic=False, accuracy=False, saved_pixels=False,
                  input_rate_is_measured=False, source=sha256(Path(__file__).read_bytes()).hexdigest())
    save("light_repeat", result)
    print("windows",len(samples),"stationary",len(stable),"both dark",result["weak_both_frames"],
          "restarts",tap.breaks,"faults",dict(faults))
    print("median across stationary windows",result["stable"])
    if not stable:
        print("all windows",result["observed"])


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("proof")
    p.add_argument("--groups", type=int, default=16)
    p.add_argument("--deadline", type=int, default=35)
    run(**vars(p.parse_args()))
