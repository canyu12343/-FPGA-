"""Test actual static solvers on two windows and three turns.
Generated images only. The timing flag is synthetic for synchronous dispatch.
Not evidence of physical latency, accuracy or field readiness.
"""
from pathlib import Path
import subprocess
import sys
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent/"turn_compare"), str(HERE.parent/"reentry"), str(HERE.parent)]
from rim_accelerate import budget
if __name__ == "__main__":
    budget.LIMIT = 269*budget.MIB
    budget.reserve()

from test_station import owner, CompareTrigger, packets, exposure, dashboard, d
from test_local_live import Rays, grid


def generate():
    stream = owner()
    stream.auto.rays = Rays(grid())
    station = CompareTrigger(stream)
    station.recover_loss = True
    series, pair = [], []
    try:
        for i in range(2):
            result = station._evaluate("target", 5, list(packets(32, i)), "search"+str(i))[0]
            d.require(result["outcome"] == "solid", result.get("evidence", {}).get("combined"))
            result["acquisition"] = dict(post_trigger=True, motion_restarts=0)
            pair.append(result)
        degrees, token = 32, "aimed"
        for visit in range(3):
            rec = exposure(station, token, list(packets(degrees, visit)))
            saved = station.report.active()
            d.require(saved and saved[0]["frame"]["id"] == rec["frames"][visit], "lost report")
            # The synchronous test_station.exposure helper explicitly bypasses
            # Trigger._run, which attaches the acquisition receipt after the
            # solver. Mirror only this envelope, just as for the two windows.
            # Do not mutate the stored report or its geometry.
            series.append(dict(saved[0], acquisition=dict(post_trigger=True, motion_restarts=0)))
            if visit < 2:
                degrees += station.series.target.turn
                token = rec["next"]
        d.require(rec["turn_comparison"]["kind"] == "compared", "missing triangle")
        return dashboard.encode(dict(pair=pair, series=series, receipt=rec))
    finally:
        station.close()


if __name__ == "__main__":
    payload = generate()
    assert len(payload) < 512*1024
    print("Synthetic scalar handoff", len(payload), "bytes", budget.check(), flush=True)
    subprocess.run(["node", str(HERE/"test_handoff.cjs")], input=payload, check=True)
