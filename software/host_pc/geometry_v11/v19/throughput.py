"""Distinct-frame accounting with a sliding 10 second floor, no FPS smoothing."""
from bisect import bisect_left, bisect_right


def window(times, begin, end, duration=10.):
    """Min/max count in *any* complete half-open window within [begin,end).

    A minimum can occur when the left boundary has just passed a frame,
    or at the first window. A maximum can be measured at a frame start.
    """
    if end <= begin or duration <= 0:
        raise ValueError("invalid interval")
    if any(a > b for a, b in zip(times, times[1:])):
        raise ValueError("out of order times")
    section = times[bisect_left(times, begin):bisect_left(times, end)]
    # Normalize once to integer nanoseconds. 0.005+10.0 and 400/40+0.005
    # must select the same boundary even after conversion from browser ms.
    ticks = 1_000_000_000
    t = [round((x-begin)*ticks) for x in section]
    span = round((end-begin)*ticks)
    width = round(duration*ticks)
    n = len(t)
    out = dict(seconds=round(end-begin, 6), count=n, average_hz=round(n/(end-begin), 4),
               width_s=duration, min_count=None, max_count=None, gap_max_ms=None)
    out["gap_max_ms"] = round(max(b-a for a, b in zip([0]+t, t+[span]))/1.e6, 3)
    if span < width:
        return out
    lo = hi = bisect_left(t, width)
    worst = 0
    for a in t:
        if a+width >= span:
            break
        hi = max(hi, bisect_left(t, a+width)-bisect_left(t, a))
        k = bisect_right(t, a+width)-bisect_right(t, a)
        if k < lo:
            lo, worst = k, a
    last = n-bisect_left(t, span-width)
    if last < lo:
        lo, worst = last, span-width
    return dict(out, min_count=lo, max_count=max(hi,last), worst_offset_s=round(worst/ticks, 5),
                floor_hz=round(lo/duration, 4))


def distinct(rows, begin, end, duration=10.):
    """Count each hardware exposure at most once, including across generation resets."""
    seen = set()
    ids = []
    times = []
    repeats = bad = lost = 0
    for when, frame in rows:
        if not begin <= when < end:
            continue
        if frame in seen:
            repeats += 1
            continue
        if ids:
            gap = (frame-ids[-1]) & 0xffffffff
            if gap >= 1 << 31:
                bad += 1
            else:
                lost += gap-1
        seen.add(frame)
        ids.append(frame)
        times.append(when)
    return dict(window(times, begin, end, duration), repeated=repeats, reversed=bad, skipped=lost,
                first=ids[0] if ids else None, last=ids[-1] if ids else None)


class Profile:
    """Bounded session trace. Nothing here contains pixels, dimensions or point coordinates."""

    STAGES = ("relay", "metadata", "planes", "localizer", "cuboid", "surface", "publish")

    def __init__(self):
        from collections import deque
        self.rx = deque(maxlen=40000)
        self.pc = deque(maxlen=40000)
        self.cube = deque(maxlen=40000)
        self.pose = deque(maxlen=40000)
        self.ms = deque(maxlen=40000)
        self.identity = deque(maxlen=40000)
        self.begin = self.end = None

    def ingest(self, rows):
        for r in rows:
            self.rx.append((r["seconds"], r["frame_id"]))
            cert = r["certificate"]
            self.identity.append((cert["tick"], r["crc32"], cert["commit_ms"], cert["alert_ms"]))

    def scalar_trace(self):
        return dict(begin=self.begin, end=self.end, frequency_hz=27000000,
                    rx=[[*r,*identity] for r,identity in zip(self.rx,self.identity,strict=True)],
                    analysed=list(self.pc), cuboid=list(self.cube), pose=list(self.pose))

    def result(self, f, meta, marks):
        pair = (marks[-1], f["frame_id"])
        self.pc.append(pair)
        solid = meta.get("solid", {})
        if solid.get("state") == "live":
            self.cube.append(pair)
        if solid.get("pose") is not None:
            p = solid["pose"]
            if (solid.get("state") != "checking" or solid.get("box") is not None
                    or p.get("fresh") is not True or p.get("metric_ready") is not False
                    or p.get("frame") != p.get("measured_frame") or p.get("frame") != pair[1]
                    or p.get("crc") != f["crc32"]):
                raise ValueError("invalid pose identity")
            self.pose.append(pair)
        self.ms.append(tuple((b-a)*1000. for a,b in zip((f["seconds"],)+marks[:-1], marks)))

    def report(self):
        import numpy as np
        if not self.pc or not self.rx or self.begin is None or self.end is None:
            return {}
        first = max(self.begin, self.rx[0][0], self.pc[0][0])
        # Warm-up is excluded only when it is also reported.
        start = first+(2. if self.end-first>12. else 0.)
        if self.end<=start:
            return {}
        durations = np.array([v for (t,_),v in zip(self.pc,self.ms) if start<=t<self.end])
        stages = {}
        if durations.size:
            q = np.percentile(durations, [50,95,99,100], axis=0).round(3)
            stages = {s:q[:,i].tolist() for i,s in enumerate(self.STAGES)}
            stages["receipt_to_panel"] = np.percentile(
                durations.sum(axis=1), [50,95,99,100]).round(3).tolist()
        return dict(warmup_s=round(start-self.begin, 4), startup_included=False,
                    first_analysis_ms=round((self.pc[0][0]-self.begin)*1000.,3),
                    max_samples=self.pc.maxlen, stage_ms_p50_p95_p99_max=stages,
                    **{k: distinct(v,start,self.end) for k,v in
                       (("rx",self.rx),("pc",self.pc),("live_cuboid",self.cube),("live_pose",self.pose))})
