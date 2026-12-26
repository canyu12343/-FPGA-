"""Paced synthetic injection. Never count handoff observations as board FPS."""
import argparse
from collections import Counter, defaultdict, deque
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
from pathlib import Path
import time

from dev_roll import DRIVER, ROOT, np, require, save, summary
from test_auto_v19 import Receiver, Scene, grid, sample, session, verify


def schedule(scene, rate):
    """Guard motion and gaps. Every scheduled exposure gets independent noise."""
    initial = scene.render()
    crossed = [scene.render(k) for k in range(1, 8)]
    # Move to a new depth without changing calibration or camera angle.
    second = scene.render(offset_px=-32., away_mm=220.)
    events = [("acquire", initial, None)]*(rate*2)
    events += [("move", view, None) for view in crossed]
    events += [("settle", crossed[-1], None)]*12
    events += [("occluded", crossed[-1], "occlusion")]*4
    events += [("empty", scene.empty, None)]*(rate//2)
    events += [("rediscover", second, None)]*(rate*2)
    events += [("remove", scene.empty, None)]*3
    return events


def run(rate, mode, *, temporal_guard=False):
    scene = Scene()
    driver = Receiver(scene.cam, rate)
    events = schedule(scene, rate)
    needed = {}
    received = set()
    states, veto_ms = defaultdict(Counter), {}
    times, release_ms, lateness, output = [], defaultdict(list), [], []
    period = driver.ticks/27.e6
    controller = session.Automatic(driver.geom, grid(), refinement=mode, temporal_guard=temporal_guard)
    # The software sensor should not render its next frame on the analysis
    # thread. Keep only eight independent payloads ahead (under 18 MB).
    renderer = ThreadPoolExecutor(max_workers=1, thread_name_prefix="analytic-sensor")
    depth = min(8, len(events))
    queued = deque()

    def prepare(index):
        _, image, fault = events[index]
        queued.append(renderer.submit(sample, image, index+99, fault))

    try:
        setup = time.perf_counter()
        for idx in range(depth):
            prepare(idx)
        queued[-1].result()
        start = time.perf_counter()
        for k, (label, _, _) in enumerate(events):
            payload = queued.popleft().result()
            if k+depth < len(events):
                prepare(k+depth)
            deadline = start+k*period
            time.sleep(max(0., deadline-time.perf_counter()))
            before = time.perf_counter()
            lateness.append((before-deadline)*1000.)
            needed.setdefault(label, before)
            args = driver.emit(payload, k)
            crc = args[0][-1]["crc32"]
            require(crc not in received, "replayed payload")
            received.add(crc)
            result = controller.update(*args)
            end = time.perf_counter()
            times.append(1000.*(end-before))
            states[label][result["state"]] += 1
            verify(result, args, ("waiting", "discovering", "checking", "live", "lost"))
            if result["state"] == "live":
                release_ms[label].append(1000.*(end-needed[label]))
            elif label in ("move", "occluded", "remove"):
                veto_ms.setdefault(label, 1000.*(end-needed[label]))
            output.append(dict(k=k, phase=label, state=result["state"],
                               reason=result.get("reason", ""), crc=crc,
                               decision_ms=times[-1], late_ms=lateness[-1]))
        duration = end-start
        log = controller.report()
        first = {name: times[0] for name, times in release_ms.items()}
        record = dict(profile=rate, epoch=driver.geom.wire.epoch,
                      rendered_ahead=depth, prepare_ms=1000.*(start-setup),
                      simulated_tick_period=int(driver.ticks), exposure_count=len(received),
                      period_ms=1000.*period, elapsed_s=duration, emissions=output,
                      states=states, first_live_ms=first, first_veto_ms=veto_ms,
                      paired_decode_decision_ms=summary(times),
                      host_late_ms=summary(lateness),
                      missed_periods=sum(x > 1000.*period for x in lateness), controller=log)
        print("synthetic only", rate, len(events), dict(states))
        print("P50/P90/P95/max ms decode+decision", summary(times),
              "host late", summary(lateness), "first", first, "veto", veto_ms)
        return record
    finally:
        renderer.shutdown(wait=True, cancel_futures=True)
        controller.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--rate", type=int, choices=(30, 42))
    parser.add_argument("--mode", choices=("seed", "refine"), default="refine")
    parser.add_argument("--temporal-guard", action="store_true")
    args = parser.parse_args()
    profiles = (args.rate,) if args.rate else (42, 30)
    from auto_roll import sources
    files = (Path(__file__), DRIVER/"test_auto_v19.py")
    identity = sources(args.mode, archive=False)
    hashes = {p.relative_to(ROOT).as_posix(): sha256(p.read_bytes()).hexdigest() for p in files}
    logs = [run(rate, args.mode, temporal_guard=args.temporal_guard) for rate in profiles]
    require(identity == sources(args.mode, archive=False) and
            all(hashes[p.relative_to(ROOT).as_posix()] == sha256(p.read_bytes()).hexdigest()
                for p in files), "mixed source revisions")
    save("auto_dynamic", dict(type="scheduled_synthetic", mode=args.mode, source={**identity, **hashes},
                              synthetic=True, hardware_fps=None, board=False, blind=False,
                              accuracy_verified=False, temporal_guard=args.temporal_guard, runs=logs))
    for report in logs:
        counts = report["states"]
        for name in ("move", "occluded", "empty", "remove"):
            require(counts[name]["live"] == 0, "unsafe publication at "+name)
        for name in ("acquire", "rediscover", "settle"):
            require(counts[name]["live"] >= 5, "failed lock at "+name)
        for name in ("move", "occluded", "remove"):
            require(report["first_veto_ms"][name] < 250., "delayed veto at "+name)
        require(report["controller"]["counts"]["withdrawn"] >= 3, "lost withdrawal")


if __name__ == "__main__":
    main()
