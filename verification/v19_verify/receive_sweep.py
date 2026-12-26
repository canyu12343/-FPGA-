"""Measure arrival on the dedicated UDP link after a verified C1/D1 trial."""
import argparse
from contextlib import nullcontext
import os
import time

from dev_roll import require, save
from prove_live import session, cloud_input, bench
from geometry_v11.v19.throughput import distinct
import wire_watch


def net():
    # Counters are supplementary. The wire counters and frame IDs remain authoritative.
    try:
        import psutil
        name = os.environ["PG200_ADAPTER"]
        v = psutil.net_io_counters(pernic=True)[name]
        return {k:getattr(v,k) for k in ("bytes_recv","packets_recv","errin","dropin")}
    except (ImportError, KeyError, OSError):
        return {}


def measure(geom, grid, mode, reader, seconds, warmup, *, nic=False):
    packets = []
    with cloud_input.live(geom, grid, reader=reader, transport=mode) as rx, \
            (wire_watch.Watch() if nic else nullcontext()) as counters:
        start = time.perf_counter()
        previous = net()
        begin = start+warmup
        end = begin+seconds
        while not rx.closed and time.perf_counter()<end:
            packets.extend(rx.drain()[0])
            time.sleep(.010)
        final = net()
    packets.extend(rx.drain()[0])
    observations = [r for r in packets if begin <= r["seconds"] < end]
    frame_ids = [(r["seconds"],r["frame_id"]) for r in observations]
    speed = distinct(frame_ids, begin, end)
    spool = rx.details()
    network = {k:v-previous[k] for k,v in final.items() if k in previous}
    quality = bench.rates(observations, seconds)
    measured = wire_watch.inside(counters.samples, begin, end, frame_ids) if nic else None
    if measured:
        print("interior NIC window", measured, flush=True)
    print(reader, "FPS", speed["average_hz"], "min/10s", speed["min_count"],
          "missing", speed["skipped"], "max gap", speed["gap_max_ms"],
          "ms input holes", spool.get("holes_at_rollover"), "NIC drop", network.get("dropin"),
          "validate ms", spool.get("validate_ms_p50_p95_max"), "failure", rx.failure, flush=True)
    return dict(reader=reader, timing=speed, checked=quality, warmup_s=warmup, network=network,
                raw_stats_include_warmup=True, decoder=dict(rx.dec.counts), spool=spool, failure=rx.failure,
                nic=measured, wire_samples=counters.samples if nic else None)


def run(proof, readers, seconds, warmup, nic=False):
    require(10<=seconds<=900 and 0<=warmup<=30, "timing")
    info,geom,grid = session(proof)
    items = []
    for reader in readers:
        items.append(measure(geom, grid, info["transport"], reader, seconds, warmup, nic=nic))
    save("rx", dict(binding=info, trials=items, type="qualified_station", images=False))
    require(all(not x["failure"] and x["timing"]["count"] and x["timing"]["repeated"]==0
                and x["timing"]["reversed"]==0 for x in items), "invalid exposure")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("proof")
    parser.add_argument("--readers", choices=("direct","wide","iocp"), nargs="+", default=["iocp"])
    parser.add_argument("--seconds", type=int, default=20)
    parser.add_argument("--nic", action="store_true", help="Sample only the dedicated link, without rendering")
    parser.add_argument("--warmup", type=int, default=2)
    run(**vars(parser.parse_args()))
