"""Validate the exact compiled panel on a long, real-clock-ratio fixture.

Record all 76 scans with the original totals, never reinterpret a stream
fixture as the one-frame Icarus bench. No receipt grants optical accuracy.
"""
from pathlib import Path
import re
import argparse
import json
import guard_panel as board
from panel_test import signature, OUT, HERE, sha


def campaign(d,rec,name):
    if not re.fullmatch(r"async_\d{8}_\d{6}_\d{6}",name):raise ValueError("bad trace name")
    target=OUT/name
    board.check(target.resolve(strict=True)==target and board.LAYOUT in rec,"wrong trace root")
    proof=json.loads(board.read(target/"async.json"))
    hz=42 if d.name.startswith("guard42_") else 30
    sig=signature(d/"src")
    board.check(proof["hz"]==hz and proof["pixels"]==70041600 and proof["synthetic"] is True
                and proof["cpp"]==sha(HERE/"panel_stream.cpp")
                and proof["driver"]==sha(HERE/"panel_stream.py")
                and all(proof[k]==v for k,v in sig.items()),"asynchronous raster source mismatch")
    logs=proof["files"]
    board.check(set(logs)=={"compile.log","verilate.log","run.log"} and
                all((target/k).resolve()==target/k and sha(target/k)==v for k,v in logs.items()),
                "simulation log changed")
    expected=[f"PASS raster {i} active {(i+1)*921600}" for i in range(76)]
    expected.append(f"PASS async full scan {hz} FPS 94050000 cycles 70041600 pixels, fresh to stale")
    board.check((target/"run.log").read_text("ascii").splitlines()==expected,
                "incomplete or failed continuous simulation")
    return dict(proof,engine="verilator",cycles=94050000,scans=76,trace=name,
                reference=sha(target/"images.bin"),test_input=sha(target/"sample.bin"),
                certificate=sha(target/"words.bin"),verifier=sha(Path(__file__)),
                proof=sha(target/"async.json"),assembly=board.sha(board.dump(rec)))


def attach(run,trace):
    rec,_,_=board.verify(run,*board.address())
    d=board.project(run)
    evidence=campaign(d,rec,trace)
    with (d/board.EVIDENCE).open("xb") as f:f.write(board.dump(evidence))
    result=board.evidence(d,rec)
    print("QUALIFIED",run,result["scans"],result["pixels"],result["receipt"])


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run")
    p.add_argument("trace")
    a=p.parse_args()
    attach(a.run,a.trace)
