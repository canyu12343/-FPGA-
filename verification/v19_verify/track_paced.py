"""Paced independent stereo poses after a verified key, with no receiver I/O.

Single process, one logical CPU. A short in-memory stimulus keeps ray casting
outside the clocked section. A missed deadline is recorded, not discarded.
"""
from collections import Counter, defaultdict
from contextlib import ExitStack
from hashlib import sha256
import json
from time import perf_counter, sleep

if __name__ == "__main__":
    from track_limits import restrict
    cpu = restrict()

from dev_roll import np, require
from test_track_motion import Inputs, Scene, arm, check_pose, verify


def stimuli(src):
    view = src.fixed
    for j in range(1, 17):
        view = Scene(yaw=34.+.40*j).render(3.*j, 1.5*j)
        yield "move", src.emit(view)
    for _ in range(7):
        yield "stationary", src.emit(view)
    for fault in ("no_depth", "occlusion", "empty"):
        yield "invalid", src.emit(src.scene.empty if fault == "empty" else view, fault)


def statistics(samples):
    return dict(zip(("median", "p95", "worst"),
                    np.round(np.percentile(samples, [50, 95, 100]), 3).tolist()))


def paced(rate, affinity=None):
    src = Inputs(rate)
    records = tuple(stimuli(src))
    record_bytes = sum(len(blob) for _, blob in records)
    require(record_bytes < 60*1024**2, "stimulus is too large")
    digest = sha256()
    for _, payload in records:
        digest.update(payload)
    received = set()
    count = defaultdict(Counter)
    elapsed, service, delay, start_late = [], [], [], []
    with ExitStack() as stack:
        driver, (controller,) = arm(src, stack, False)
        period = driver.ticks/27.e6
        start = perf_counter()
        for j, (phase, payload) in enumerate(records):
            deadline = start+j*period
            remaining = deadline-perf_counter()
            if remaining > 0.:
                sleep(remaining)
            before = perf_counter()
            args = driver.emit(payload, j+11)
            # Delivery delays must not refresh an old stimulus. The scheduled
            # arrival is its timestamp, even if the CPU processes it late.
            args[0][-1]["seconds"] = deadline
            available = perf_counter()
            outcome = controller.update(*args)
            end = perf_counter()
            crc = args[0][-1]["crc32"]
            require(crc not in received, "duplicated exposure")
            received.add(crc)
            start_late.append((before-deadline)*1000.)
            elapsed.append((end-before)*1000.)
            service.append((end-available)*1000.)
            delay.append((end-deadline)*1000.)
            show = check_pose(outcome, args)
            key = "pose" if show else outcome["state"]
            count[phase][key] += 1
            if end-deadline > .25:
                require(not show and "box" not in outcome, "stale measurement")
            if phase == "invalid":
                require(not show and "box" not in outcome, "invalid exposure shown")
            elif phase == "move":
                require("box" not in outcome, "moving dimensions shown")
            elif key == "live":
                verify(outcome, args, ("live",))
        coverage = count["move"]["pose"] >= 12 and count["stationary"]["live"] >= 3
        summary = dict(stimulus_sha256=digest.hexdigest(), frames=len(received),
                       stimulus_bytes=record_bytes, synthetic=True, board=False,
                       logical_cpu=affinity, coverage_ok=coverage,
                       meets_period=coverage and max(delay) <= period*1000.,
                       hardware_fps=None, includes_acquisition=False, epoch=driver.geom.wire.epoch,
                       initial_worker_separate_ms=round(src.key[2], 3), counts=count,
                       period_ms=round(period*1000., 5), decision_ms=statistics(service),
                       decode_and_decision_ms=statistics(elapsed),
                       delivery_late_ms=statistics(start_late), schedule_to_output_ms=statistics(delay),
                       missed_next_deadline=sum(d > period*1000. for d in delay),
                       missed_two_deadlines=sum(d > period*2000. for d in delay))
        print(json.dumps(summary, ensure_ascii=True, sort_keys=True))
        require(len(received) == len(records), "missing exposure")
        require(coverage, "trajectory coverage")


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--rate", choices=(42, 30), type=int, default=42)
    args = parser.parse_args()
    paced(args.rate, cpu)
