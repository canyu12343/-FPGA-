"""Join host/browser stage observations by verified synthetic exposure.

The receiver also adds v10_verify to sys.path. Keep this name unambiguous.
"""
from bisect import bisect_left, bisect_right
from collections import Counter
import math

from geometry_v11.v19.throughput import window

NS = 1_000_000_000


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def stats(values):
    x = sorted(values)
    if not x:
        return None
    return dict(n=len(x), **{k:round(x[math.ceil(len(x)*p)-1], 3)
                             for k, p in (("p50", .5), ("p95", .95), ("p99", .99), ("max", 1))})


def clocks(page, session):
    def anchor(rows):
        require(len(rows) == 8 and all(a <= b and s == session for a, b, _, s in rows),
                "invalid clock session")
        a, b, qpc, _ = min(rows, key=lambda r:r[1]-r[0])
        return (a+b)/2, qpc, (b-a)/2
    a, p, e = anchor(page["before"])
    b, q, f = anchor(page["after"])
    drift = (q-p)*1000-(b-a)
    require(b > a and q > p and max(e, f) < 20 and abs(drift) < 50, "unreliable clock")
    return (lambda t:p+(q-p)*(t-a)/(b-a)), dict(half_rtt_ms=max(e, f), drift_ms=drift)


def floor(events, start, end):
    times = sorted(events.values())
    result = window(times, start, end)
    # Preserve the exact first worst left endpoint, including the 1 ns step
    # *after* the left event. The rounded offset in window() is descriptive.
    t = [round((a-start)*NS) for a in times if start <= a < end]
    width, span = 10*NS, round((end-start)*NS)
    count, lo = min([(bisect_left(t, width), 0)] +
                    [(bisect_right(t, x+width)-bisect_right(t, x), x+1)
                     for x in t if x+width < span])
    require(count == result["min_count"], "rolling-window disagreement")
    return dict(result, worst_start_ns=lo, worst_end_ns=lo+width)


def report(start, end, labels, prof, pipe, page, opts):
    from exercise_chain import TICK, PERIOD
    clock, calibration = clocks(page, prof.begin)
    require(clock(page["raf"][0]) < start and clock(page["raf"][-1]) >= end,
            "incomplete rAF coverage")
    require(len(prof.xyz_identity) == len(prof.pc), "missing host XYZ")
    identity = {i:(gen, rxgen, epoch, cal, xyz, n)
                for i, gen, rxgen, epoch, cal, xyz, n in prof.xyz_identity}
    counters = Counter()
    stages = {}

    def add(name, rows):
        first = stages[name] = {}
        for t, i in sorted(rows):
            require(i in labels, "unissued exposure at "+name)
            if i in first:
                counters[name] += 1
            else:
                first[i] = t

    add("generated", [(v[0], i) for i, v in labels.items()])
    add("received", prof.rx)
    add("published", prof.pc)
    add("selected", pipe.chosen)
    add("written", pipe.written)
    add("verified", [(clock(r[-1]), r[0]) for r in page["decode"]])
    add("painted", [(clock(r[3]), r[0]) for r in page["paint"]])
    add("observed", [(clock(r[0]), r[1]) for r in page["frames"]])
    require(not any(counters[k] for k in ("received","published","painted","observed")),
            "duplicate admission, publication, paint or observation")
    require(stages["received"].keys() == labels.keys(), "unmatched receipt")
    for (t, i), (tick, crc, *_) in zip(prof.rx, prof.identity, strict=True):
        require((tick, crc) == (i*TICK, labels[i][3]), "receipt mismatch")
    for i, xyz in identity.items():
        require(xyz[2] == 99 and xyz[4] == labels[i][4], "host XYZ mismatch")
    decoded = {}
    for i, crc, head, body, done in page["decode"]:
        require(i in stages["selected"] and crc == labels[i][3] and head <= body <= done,
                "decode identity or time")
        decoded.setdefault(i, []).append((head, body, done))
    paints = {}
    for i, crc, enter, finish, a, b, c in page["paint"]:
        require(i in decoded and crc == labels[i][3] and enter <= a <= b <= c <= finish,
                "paint identity or time")
        prior = [r for r in decoded[i] if r[2] <= enter]
        require(prior, "paint before verification")
        paints[i] = (*prior[-1], enter, finish, a, b, c)

    costs = {}
    for t, i, crc, key, xyz, cal, gen, rxgen, n, low, high, points, age in page["frames"]:
        expected = "%08x-%016x-%08x" % (i, i*TICK, crc)
        require(i in paints and i in identity and key == expected and
                identity[i] == (gen, rxgen, 99, cal, xyz, n) and
                labels[i][3:] == (crc, xyz, low, high), "rAF source, probe or CRC mismatch")
        h, body, done, enter, finish, a, b, c = paints[i]
        require(finish <= t and 0 <= age < 250 and
                1000*(clock(t)-labels[i][0]) >= -calibration["half_rtt_ms"]-.8,
                "rAF outside lifetime")
        if start <= clock(t) < end:
            costs[i] = dict(generation_ms=labels[i][2], scheduler_ms=(labels[i][0]-labels[i][1])*1000,
                            rx_to_publish_ms=(stages["published"][i]-stages["received"][i])*1000,
                            publish_to_header_ms=(clock(h)-stages["published"][i])*1000,
                            body_ms=body-h, verify_ms=done-body, wait_ms=enter-done,
                            show_ms=finish-enter, draw_ms=b-a, space_ms=c-b,
                            paint_to_raf_ms=t-finish, rx_to_raf_ms=(clock(t)-labels[i][0])*1000)
    require(costs, "no verified rAF observation in measurement window")
    floors = {name:floor(rows, start, end) for name, rows in stages.items()}
    worst = floors["observed"]
    left, right = worst["worst_start_ns"], worst["worst_end_ns"]

    def inside(t):
        return start <= t < end and left <= round((t-start)*NS) < right

    gap = {}
    for name, first in stages.items():
        ids = {i for i, t in first.items() if inside(t)}
        observed = stages["observed"]
        unseen = sorted(ids-observed.keys())
        gap[name] = dict(count=len(ids), never_observed=len(unseen), sample_ids=unseen[:16],
                         outside=sum(i in observed and not inside(observed[i]) for i in ids))
    require(gap["observed"]["count"] == worst["min_count"], "worst window identity")
    local = [i for i, t in stages["observed"].items() if inside(t)]
    def timing(ids):
        return {k:stats(costs[i][k] for i in ids) for k in next(iter(costs.values()))}

    observed = sorted((t, i) for i, t in stages["observed"].items() if start <= t < end)
    events = [(start, None), *observed, (end, None)]
    stalls = [dict(ms=round((b-a)*1000, 3), at_ms=round((a-start)*1000, 3), before=i, after=j)
              for (a,i), (b,j) in zip(events, events[1:]) if b-a >= 2*PERIOD]
    planned = math.ceil((1.5+opts["seconds"])/PERIOD)-math.ceil(1.5/PERIOD)
    issued = [row for row in labels.values() if start <= row[1] < end]
    missing = Counter(reason for t, reason in page["missing"] if start <= clock(t) < end)
    relay = [r for r in page["relaySamples"] if r[0] in costs]
    intervals = ("hint_to_arm", "arm_to_previous_paint", "arm_to_next_request",
                 "verified_minus_next_request", "verified_to_enter")
    relay_us = {name:stats(r[i] for r in relay) for i, name in enumerate(intervals, 1)}
    require(opts["eyes"]!="frozen" or not prof.cube,"model on frozen eyes")
    return dict(source="generated", board=False, measured_screen=False, images=False,
                protocol="OSR3/E99", viewport=[1536,900], xyz_raster=page["sizes"],
                fast_track=pipe.auto.kernels is not None, split_surface=pipe.side is not None,
                options=opts, clock=calibration, planned=planned, skipped_slots=planned-len(issued),
                generator_ms=stats(r[2] for r in issued),
                scheduler_ms=stats((r[0]-r[1])*1000 for r in issued),
                stages=floors, duplicate_events=dict(counters), same_worst_window=gap,
                observed_latency=timing(costs), worst_observed_latency=timing(local),
                gap_count=len(stalls), longest_gaps=sorted(stalls,key=lambda r:-r["ms"])[:12],
                raf=window([clock(t) for t in page["raf"]], start, end),
                missing_raf=dict(missing), transport_whole_run=page["transport"],
                header_reads=page["headerReads"], relay=page.get("relay"),
                relay_samples=len(relay), relay_us=relay_us, slab=page.get("slab"))


def transport(start,end,labels,prof,pipe,client,opts,*,tick):
    """Through the final JS validator. Explicitly no rendering stages."""
    require(type(tick) is int and tick>0 and abs(end-start-opts['seconds'])<1.e-6 and
            10<=opts['seconds']<=15,'invalid observation interval')
    clock,cal=clocks(client,prof.begin)
    require(clock(client['before'][-1][1])<start and clock(client['after'][0][0])>=end,
            'short transport window')
    stages={}
    def add(name,rows):
        stamped={}
        for t,i in rows:
            require(i not in stamped and i in labels,'unknown or duplicated exposure '+name)
            stamped[i]=t
        stages[name]=stamped
        return stamped

    add('generated',[(v[0],i) for i,v in labels.items()])
    require(add('receiver',prof.rx).keys()==labels.keys(),'unmatched receipt')
    for (_,i),(stamp,crc,*_) in zip(prof.rx,prof.identity,strict=True):
        require((stamp,crc)==(i*tick,labels[i][3]),'source integrity')
    published=add('published',prof.pc)
    host_model=add('host_model',prof.cube)
    require(host_model.items()<=published.items() and
            (opts['eyes']!='frozen' or not host_model),'unexpected host model')
    selected=add('selected',pipe.chosen)
    written=add('written',pipe.written)
    xyz={i:(gen,rx,epoch,cam,crc,n) for i,gen,rx,epoch,cam,crc,n in prof.xyz_identity}
    require(xyz.keys()==published.keys() and len(xyz)==len(prof.xyz_identity)
            and selected.keys()==written.keys() and selected.keys()<=published.keys()
            and all(t<=written[i] for i,t in selected.items()),
            'incomplete sender log')
    decoded,full,fresh=[],[],[]
    times=[]
    for i,crc,key,points,cam,gen,rx,n,low,high,head,ready,done,model,age in client['rows']:
        require(key=='%08x-%016x-%08x'%(i,i*tick,crc) and i in written and
                labels[i][3:]==(crc,points,low,high) and
                xyz[i]==(gen,rx,99,cam,points,n) and head<=ready<=done,'frame identity')
        t=clock(done)
        lag=(t-labels[i][0])*1000
        require(type(model) is bool and model==(i in host_model),'model proof mismatch')
        require(math.isfinite(age) and age>=0
                and math.isfinite(lag) and lag>=-cal['half_rtt_ms']-.8,'invalid latency')
        decoded.append((t,i))
        if start<=t<end:
            times.append((lag,ready-head,done-ready,1000*(published[i]-labels[i][0]),
                          1000*(selected[i]-published[i]),1000*(written[i]-selected[i])))
        # Use both clocks. Never salvage an old result by calling it new.
        if lag<250 and age+done-head<250:
            fresh.append((t,i))
            if model:
                full.append((t,i))
    require(add('verified',decoded).keys()==written.keys() and times,'incomplete reads')
    add('fresh',fresh)
    add('current_model',full)
    cuts={}
    for name,values in stages.items():
        cuts[name]=floor(values,start,end)
    fields=('receiver_to_check','body','verify','publish','waiting','write')
    period=tick/27e6
    planned=math.ceil((1.5+opts['seconds'])/period)-math.ceil(1.5/period)
    issued=[r for r in labels.values() if start<=r[1]<end]
    return dict(source='generated_static_e99',hardware=False,viewport=False,eyes=opts['eyes'],
                planned=planned,skipped_slots=planned-len(issued),
                generator_ms=stats(r[2] for r in issued),
                scheduler_ms=stats(1000*(r[0]-r[1]) for r in issued),
                fast_track=pipe.auto.kernels is not None,split_surface=pipe.side is not None,
                seconds=opts['seconds'],stages=cuts,client_kib=client['peak_kib'],
                total_204=client['empty'],offline_polls=client.get('offline',0),calibration=cal,
                ms={k:stats(v) for k,v in zip(fields,zip(*times),strict=True)})
