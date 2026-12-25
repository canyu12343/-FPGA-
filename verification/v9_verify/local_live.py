"""Replay a frozen local OSC9 run from raw artifacts. The original worker stays byte-identical.
Run --check after --run. The comparison is on bytes of the full report, not Python
object types that JSON cannot preserve (numeric keys and tuples).
"""
import argparse,json
from pathlib import Path
from osc9_worker import local_live as worker
from osc9_worker.local_live import seal,compare,sha,check,ART,directory,stage

HERE=Path(__file__).resolve()


def raw_files(d):
    files=[d/"hashes.json",d/"src/local_live.py",d/"src/job.json"]
    for label,cases in (("identity",worker.CASES),("synthetic",worker.WARP)):
        q=d/label
        files.extend([q/"input.bin",q/"run.exe",q/"compile.log",q/"verilate.log"])
        for tag,n,skew,mode in cases:
            p=q/tag
            files.extend([p/"exit.txt",p/"run.log",p/"grid_boot.hex",p/"frames.wire"])
            files.extend(sorted(p.glob("core_*.raw")))
    return {p.relative_to(d).as_posix():sha(p) for p in files}


def representation(result):
    return json.dumps(result,indent=2,allow_nan=False).encode("utf-8")


def digest(d):
    receipt=ART/(d.name+".json")
    return dict(format="OSC9-raw-1",snapshot=d.name,raw_files=raw_files(d),
                report_sha256=sha(receipt),verifier=sha(HERE),worker=sha(worker.HERE))


def verify_receipt(d):
    # Used by release preflight. Require the exact replayed files (including raw core outputs).
    proof=ART/("raw_verify_"+d.name+".json")
    check(proof.read_bytes()==representation(digest(d)),"unverified or changed raw observations")
    return proof


def replay(d):
    before=digest(d)
    evidence=dict(system="Windows",project=d.name,job=seal(d),raw=sha(d/"hashes.json"),simulated_only=True,
                  runner_sha256=sha(worker.HERE),tests={})
    for label,warp in (("identity",False),("synthetic",True)):
        result=worker.batch(d,label,warp,True)
        check(all(row.get("exit")==0 and not row.get("failure") for row in result["cases"].values()),"case failure")
        evidence["tests"][label]=result
    compare(evidence)
    evidence["passed"]=True
    seal(d)
    report=ART/(d.name+".json")
    # This equality includes every packet hash, counter, tuple, integer and order of all keys.
    check(report.read_bytes()==representation(evidence),"regenerated report bytes differ")
    check(digest(d)==before,"source changed during audit")
    proof=ART/("raw_verify_"+d.name+".json")
    if not proof.exists():worker.write(proof,representation(before))
    verify_receipt(d)
    print("PASS raw OSC9 replay: all cases, original execution, exact receipt bytes",proof)


if __name__=="__main__":
    cli=argparse.ArgumentParser()
    op=cli.add_mutually_exclusive_group(required=True)
    op.add_argument("--stage",action="store_true")
    op.add_argument("--run")
    op.add_argument("--check")
    a=cli.parse_args()
    if a.stage:stage()
    elif a.run:worker.full(directory(a.run,"live_sim"),False)
    else:replay(directory(a.check,"live_sim"))

