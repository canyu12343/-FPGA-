"""Isolated paired A/B. The release modules remain unchanged.

The synthetic branch compares complete controller outputs and qualified
failure reasons. The 27 development groups exercise unchanged decoded pixels
and already sealed hypotheses; they do not count as post-anchor exposures.
No images, dimensions, camera labels or per-scene scores are written.
"""
from collections import defaultdict, Counter
from copy import copy
from contextlib import ExitStack
from datetime import datetime
from hashlib import sha256
import json
from pathlib import Path
from time import perf_counter, perf_counter_ns

if __name__ == "__main__":
    from track_limits import restrict
    cpu = restrict()

from dev_roll import np, read, samples, require, plain, ROOT
from fast_track_build import load
from fast_track_profile import active, stream
from test_track_motion import (Inputs, Receiver, Scene, check_pose, replacements,
                               verify, read as unpack)
from geometry_v11 import measure
from geometry_v11.joint import current
from geometry_v11.optics import native
from geometry_v11.v19 import fast_track, acquire, track_session
from geometry_v11.v19.probe_backend import install
from geometry_v11.v19.lock import Lock


ARCHIVE = "auto_roll_20261226_122511_124646.json"
FAULTS = ("occlusion", "local", "close_patch", "empty", "right", "flat", "no_depth",
          "no_confidence", "nearer", "held_right", "held_left", "old_pair",
          "old_depth", "wrong_left", "wrong_right", "affine", "skew", "age",
          "segment", "detached", "meta", "gap", "thin_strip", "horizontal",
          "vertical", "split_exposure", "no_appearance")


def sources():
    here = Path(__file__).resolve().parent
    core = fast_track.SOURCE.parent
    items = [*here.glob("fast_track*.py"), here/"test_track_motion.py", here/"test_auto_v19.py",
             here/"dev_roll.py", here/"track_limits.py", core/"fast_track.cpp", core/"fast_track.py",
             core/"session.py", core/"track_session.py", core/"lock.py", core/"track_remeasure.py",
             core/"probe_backend.py", core/"tracked_fit.py",
             core/"track_rigid.py", core/"acquire.py", core.parent/"joint"/"current.py",
             core.parent/"measure.py", core.parent.parent/"geometry_v10"/"signal_panel.py",
             core.parent.parent/"udp_contest_v9.py"]
    return {x.relative_to(ROOT).as_posix(): sha256(x.read_bytes()).hexdigest() for x in items}


def seal(report):
    path = fast_track.OUTPUT / ("paired_"+datetime.now().strftime("%Y%m%d_%H%M%S_%f")+".json")
    data = json.dumps(report, sort_keys=True, allow_nan=False, default=plain, indent=2).encode()
    digest = sha256(data).hexdigest()
    with path.open("xb") as out:
        out.write(data)
    with path.with_suffix(".sha256").open("x", encoding="ascii") as out:
        out.write(digest+"\n")
    print("SAVED", path.name, digest)


class Audited:
    """Counts only actual native results, not fallback calls."""
    def __init__(self, kernels):
        self.kernels = kernels
        self.calls = Counter()

    def scan(self, frame, data):
        value = self.kernels.scan(frame, data)
        self.calls["scan" if value is not None else "scan_fallback"] += 1
        return value

    def surface(self, patch, q, conf):
        try:
            value = self.kernels.surface(patch, q, conf)
        except measure.NUMERIC:
            self.calls["surface_rejection"] += 1
            raise
        self.calls["surface" if value is not None else "surface_fallback"] += 1
        return value


def canonical(output):
    return json.dumps({k: v for k, v in output.items() if k not in ("seed_ms", "live_ms")},
                      sort_keys=True, allow_nan=False, default=plain)


def baseline_scan(frame, data):
    return fast_track.Inspection(acquire.eye_keys(frame),
             measure.check_signal(frame["raw_left"], frame["raw_right"], False),
             all(isinstance(a, np.ndarray) and a.dtype == frame[k].dtype
                 and not a.flags.writeable and np.array_equal(a, frame[k])
                 for a, k in zip(data, measure.PLANES)))


def guarded(operation):
    try:
        return "ok", operation()
    except measure.NUMERIC as exc:
        return str(exc), None


def observation(raw):
    pixels = unpack(raw)
    frame = dict(raw=raw, **{k: pixels[k] for k in pixels.dtype.names})
    return frame, measure.planes(frame)


class Pairs:
    def __init__(self, kernels):
        self.kernel = kernels
        self.audit = Audited(kernels)
        self.times = defaultdict(list)
        self.outcomes = defaultdict(Counter)

    def compare(self, name, call):
        results, elapsed = [None, None], [None, None]
        sequence = (1, 0) if len(self.times[name]) % 2 else (0, 1)
        for trial in sequence:
            start = perf_counter_ns()
            c0 = active()
            results[trial] = call(trial)
            cycles = active()-c0
            elapsed[trial] = (cycles, (perf_counter_ns()-start)/1.e6)
        self.times[name].append(elapsed)
        return results

    def summary(self):
        report = {}
        for name, rows in self.times.items():
            c, wall = np.array(rows).transpose(2, 0, 1)
            report[name] = dict(n=len(c), ab=(len(c)+1)//2, ba=len(c)//2,
                                mc=np.round(c.sum(axis=0)/1.e6, 4).tolist(),
                                reduction_pct=round(100.*(1.-c[:, 1].sum()/c[:, 0].sum()), 3),
                                median_ratio=round(float(np.median(c[:, 1]/c[:, 0])), 4),
                                wall_p50_p95_ms=np.round(np.percentile(wall, [50, 95], axis=0), 4).tolist(),
                                outcomes=dict(self.outcomes[name]))
        return report

    def launch(self, src, stack):
        self.driver = Receiver(src.scene.cam, src.rate)
        # Separate the two installation targets but retain the same original
        # geometry, chart and raw arrays. The baseline must stay unmodified.
        other = copy(src)
        key = copy(src.key[0])
        key.lock = copy(key.lock)
        key.lock.engine = copy(key.lock.engine)
        if key.lock.calibration is not None:
            key.lock.calibration = copy(key.lock.calibration)
            key.lock.calibration.engine = key.lock.engine
        other.key = (key, *src.key[1:])
        ctor = lambda *a, **kw: track_session.Automatic(*a, **kw, kernels=self.audit)
        self.controls = (src.prepared(track_session.Automatic, stack), other.prepared(ctor, stack))
        for k in range(11):
            raw = src.initial[k] if k < 8 else src.emit(src.fixed)
            args = self.driver.emit(raw, k)
            result = self.update("priming", args)
            if k >= 9:
                verify(result, args, ("live",))
        require(all(isinstance(x.live, track_session.Follow) for x in self.controls), "missing key")
        require(type(src.key[0].lock.engine.patch) is current.Patches and
                type(key.lock.engine.patch) is not current.Patches, "shared patch implementation")

    def update(self, phase, args):
        a, b = self.compare(phase, lambda i: self.controls[i].update(*args))
        require(canonical(a) == canonical(b), ("controller mismatch", phase, a["state"], b["state"]))
        baseline, trial = self.controls
        metrics = {k: v for k, v in trial.stats.items() if k not in ("fast_inputs", "fast_patches")}
        require(dict(baseline.stats) == metrics, ("decision counter mismatch", phase))
        for attr in ("routes", "states", "recent", "reason", "votes", "failures"):
            require(getattr(self.controls[0], attr) == getattr(self.controls[1], attr),
                    ("history mismatch", phase, attr))
        self.outcomes[phase]["pose" if "pose" in a else a.get("reason") or a["state"]] += 1
        return a

    def synthetic(self, repeat):
        src = Inputs(42)
        stamps = set()
        for idx in range(repeat):
            with ExitStack() as stack:
                self.launch(src, stack)
                for k, (phase, raw) in enumerate(stream(src), 11):
                    args = self.driver.emit(raw, k)
                    token = args[0][-1]["crc32"]
                    require(token not in stamps, "repeated synthetic frame")
                    stamps.add(token)
                    result = self.update(phase, args)
                    if phase in ("short", "moving"):
                        require(check_pose(result, args), "lost motion")
                    elif phase != "settle":
                        verify(result, args, ("live",))
            print("synthetic pairs", idx+1, len(stamps), flush=True)
        return len(stamps)

    def faults(self):
        src = Inputs(42)
        displaced = Scene().render(12.)
        moving = Scene(yaw=36.).render(18., 4.)
        for fault in FAULTS:
            with ExitStack() as stack:
                self.launch(src, stack)
                before = src.emit(displaced)
                args = self.driver.emit(before, 11)
                require(check_pose(self.update("challenge", args), args), "missing positive "+fault)
                raw = replacements(src, before, moving, fault)
                options = {"skew": dict(skew=1.5), "age": dict(age=.31),
                           "segment": dict(segment=2)}.get(fault, {})
                ring, meta, data = self.driver.emit(raw, 13 if fault == "gap" else 12, **options)
                if fault == "meta":
                    meta["frame"]["id"] += 1
                if fault == "detached":
                    data = measure.planes(ring[-2])
                outcome = self.update("rejected", (ring, meta, data))
                require("pose" not in outcome and "box" not in outcome, ("fault published", fault))

    def inspect(self, category, frame, data):
        a, b = self.compare(category, lambda trial:
                            (self.kernel.scan if trial else baseline_scan)(frame, data))
        require(b is not None and a == b, ("scan mismatch", category))
        self.outcomes[category]["aligned" if b.attached else "detached"] += 1

    def edge_cases(self):
        require(fast_track.connect() is self.kernel, "DLL not cached")
        try:
            fast_track.Kernels(fast_track.MODULE, "0"*64)
        except ValueError:
            pass
        else:
            raise ValueError("accepted wrong DLL digest")
        for grey in (0, 15, 16, 21, 22, 32, 33, 247, 248, 255):
            frame, data = observation(bytes([grey])*640*480*7)
            self.inspect("signal", frame, data)
        rng = np.random.default_rng(1703)
        frame, data = observation(rng.bytes(640*480*7))
        for i in range(4):
            for y, x in ((0, 0), (200, 317), (479, 639)):
                for shift in ((0, 8) if i == 2 else (0,)):
                    altered = list(data)
                    altered[i] = data[i].copy()
                    altered[i][y, x] ^= 1 << shift
                    altered[i].flags.writeable = False
                    self.inspect("single_bit", frame, altered)
        require(self.kernel.scan(frame, (*data[:-1], data[-1].copy())) is None,
                "mutable detached buffer accepted")
        require(self.kernel.scan(dict(frame, left=frame["left"][::-1]), data) is None,
                "noncanonical source accepted")
        require(self.kernel.scan(dict(frame, raw=bytearray(frame["raw"])), data) is None,
                "mutable source accepted")
        require(self.kernel.scan(frame, (*data[:-1], data[-1][:, ::-1])) is None,
                "unsupported stride accepted")
        # Exactly at the two brightness fraction boundaries, plus one sample
        # on either side. No reference labels or camera observations involved.
        for level, other, n in ((15, 24, int(.65*12288)), (248, 128, 12288//8)):
            for shift in (-1, 0, 1):
                image = unpack(frame["raw"]).copy()
                sample = np.where(np.arange(12288) < n+shift, level, other).reshape(96, 128)
                for eye in ("raw_left", "raw_right"):
                    image[eye][48:432:4, 64:576:4] = sample
                self.inspect("fraction", *observation(image.tobytes()))
        self.surface_boundaries()

    def probes(self, patch, data, name):
        a, b = self.compare(name, lambda trial:
                            guarded(lambda: self.audit.surface(patch, *data) if trial
                                    else current.Patches.measure(patch, *data)))
        require(a[0] == b[0], "surface reason mismatch")
        self.outcomes[name][a[0]] += 1
        if a[0] == "ok":
            require(a[1][2] == b[1][2] and all(x.dtype == y.dtype and x.shape == y.shape
                    and x.tobytes() == y.tobytes() for x, y in zip(a[1][:2], b[1][:2])),
                    "surface numeric mismatch")
        return a

    def surface_boundaries(self):
        # Two always-supported faces expose *every* third-face veto as a
        # count/weight change, including cases where the final box is valid.
        rng = np.random.default_rng(9981)
        for rows, cols in ((2, 13), (2, 1024), (3, 32)):
            p = current.Patches.__new__(current.Patches)
            shape = (rows, cols)
            p.y, p.x = (a.ravel() for a in np.indices(shape))
            p.by_face = [np.flatnonzero(p.y == k) for k in range(rows)]
            p.regions = [[*np.array_split(ids, 4), *np.array_split(ids[::-1], 4)]
                         for ids in p.by_face]
            q = np.full(shape, 512, "<u2")
            c = np.full(shape, 0xc2, "u1")
            p.seed = np.full(q.size, 8., "<f8")
            p.reference = p.seed.copy()
            require(self.kernel.surface(p, q.astype("f4"), c) is None, "floating Q6 accepted")
            require(self.kernel.surface(p, q, c.astype("u2")) is None, "wide confidence accepted")
            p.x[0] = cols
            require(self.kernel.surface(p, q, c) is None, "out of image accepted")
            p.x[0] = 0
            p.seed[0] = np.nan
            require(self.kernel.surface(p, q, c) is None, "NaN accepted")
            p.seed[0] = 8.
            for _ in range(10):
                jitter = rng.normal(0., .16, q.size)
                p.seed[:] = 8.+jitter
                self.probes(p, (q, c), "surface_limits")
            p.seed.fill(8.)
            if rows != 3:
                c[0, :] = 0
                require(self.probes(p, (q, c), "surface_limits")[0] == "lost_second_surface",
                        "dropped mandatory face")
                continue
            for flag in range(256):
                c[0, :] = flag
                outcome, arrays = self.probes(p, (q, c), "flags")
                require(outcome == "ok" and arrays[2][0] == (cols if flag & 0xd2 == 0xc2 else 0),
                        "bit-mask mismatch")
            c[0, :] = 0xc2
            for value in (0, 1, 6143, 6144, 65535):
                q[0, :] = value
                p.seed[:cols] = p.reference[:cols] = value/64.
                self.probes(p, (q, c), "surface_limits")
            q[0, :] = 512
            for sign in (-1, 1):
                for bound in (.24, .50, .78, .50/1.4826):
                    base = 8.+sign*bound
                    for v in (np.nextafter(base, -np.inf), base, np.nextafter(base, np.inf)):
                        p.seed.fill(8.)
                        p.reference.fill(8.)
                        if bound == .24:
                            p.reference[:cols] = v
                        elif bound == .78:
                            p.seed[:cols:3] = v
                        elif bound == .50:
                            p.seed[:cols] = v
                        else:
                            p.seed[:cols:2], p.seed[1:cols:2] = v, 16.-v
                        self.probes(p, (q, c), "surface_limits")

    def native(self):
        pack = read(ARCHIVE)
        require(pack["type"] == "v19_auto_development" and pack["development_only"] and
                not pack["board"] and not pack["blind"] and pack["mode"] == "refine", "wrong pack")
        groups, usable = 0, 0
        for token, raw, cam in samples():
            row = pack["rows"][token]
            groups += 1
            seed = row["auto"]
            if "dims" in seed:
                usable += 1
                floor = row["trace"].get("floor", row["trace"].get("walls"))
                chart = native.Chart((floor["normal"], floor["height_mm"]), cam)
                ev = native.Evidence(raw)
                engine = current.Refit(chart, ev.eyes, *ev.observed, seed)
                other = copy(engine)
                install(other, self.audit, counts=Counter())
                require(type(engine.patch) is current.Patches and
                        type(other.patch) is not current.Patches, "shared development patch")
                solvers = tuple(Lock(e, ev.eyes, differential=True, stable=ev.observed[1])
                                for e in (engine, other))
            for packet in raw:
                frame, data = observation(packet.tobytes())
                self.inspect("raw_dev", frame, data)
                if "dims" not in seed:
                    continue
                self.probes(engine.patch, data[2:], "patch_dev")
                a, b = self.compare("lock_dev", lambda trial:
                                    guarded(lambda: solvers[trial].update(data[:2], *data[2:])))
                require(a[0] == b[0] and (a[0] != "ok" or canonical(a[1]) == canonical(b[1])),
                        "measurement mismatch")
                self.outcomes["lock_dev"][a[0]] += 1
            if groups % 9 == 0:
                print("native groups", groups, flush=True)
        require(groups == 27 and usable == 19, "unexpected coverage")
        return dict(groups=groups, fitted=usable, receipt=ARCHIVE, independent_exposures=False)


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--synthetic", type=int, default=0)
    parser.add_argument("--faults", action="store_true")
    parser.add_argument("--dev", action="store_true")
    args = parser.parse_args()
    require(0 <= args.synthetic <= 5, "use 0 to 5 synthetic runs")
    version = sources()
    kernels, stamp = load()
    pairs = Pairs(kernels)
    report = dict(cpu=cpu, build=stamp, source=version, board=False, blind=False,
                  headers=["baseline", "combined"], synthetic=0)
    start = perf_counter()
    pairs.edge_cases()
    if args.synthetic:
        report["synthetic"] = pairs.synthetic(args.synthetic)
    if args.faults:
        pairs.faults()
        report["faults"] = FAULTS
    if args.dev:
        report["development"] = pairs.native()
    report["duration_s"] = round(perf_counter()-start, 3)
    report["measured"] = pairs.summary()
    report["kernel_calls"] = dict(pairs.audit.calls)
    require(not any(v for k, v in pairs.audit.calls.items() if "fallback" in k), "unexpected fallback")
    if args.synthetic or args.faults:
        require(pairs.audit.calls["scan"] > 0, "native controller disabled")
    print(json.dumps(report["measured"], indent=1), flush=True)
    require(version == sources(), "code changed during trial")
    seal(report)


if __name__ == "__main__":
    main()
