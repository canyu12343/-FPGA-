"""Recover the interrupted 20261219 run without ever rescoring a method.
Existing rows and the traceback are evidence. Reconstruct the interrupted
failure from them, then compute only absent (pool,scene,method) tuples.
No effect on geometry, parameters, inputs or frozen sources.
"""
import os,sys,json,traceback,time
from freeze import OUT,SNAP,ROOT,verify,sha
verify()
os.environ["GEO_DATA"]=str(ROOT)
sys.path.insert(0,str(SNAP/"verification/v7_verify/geometry"))
import evaluate as ev
import field
assert ev.SRC==SNAP
assert str(ev.live.__file__).startswith(str(SNAP))
assert str(ev.joint.__file__).startswith(str(SNAP))

methods=("joint_H","v7_old","v7_new")
orig=OUT/"held.jsonl"
part=OUT/"held_resume.jsonl"
trace=OUT/"held.err"
control=OUT/"resume_manifest.json"
if (OUT/"held.ok").exists():
    raise SystemExit("Scoring was already completed")
manifest={p.name:sha(p) for p in (orig,trace,OUT/"freeze.json",__import__("pathlib").Path(__file__))}
if control.exists():
    if json.loads(control.read_text())!=manifest:raise RuntimeError("resume evidence changed")
else:
    control.write_text(json.dumps(manifest,indent=2))
rows=[json.loads(x) for x in orig.read_text(encoding="utf8").splitlines()]
seen={(r["pool"],r["scene"],r["method"]) for r in rows}
assert len(seen)==len(rows)
last=rows[-1]
reason=trace.read_text(encoding="utf8",errors="replace")
assert last["pool"]=="parcel" and last["method"]=="joint_H" and "metrology_initial.py" in reason and "IndexError" in reason
if part.exists():
    for line in part.read_text(encoding="utf8").splitlines():
        row=json.loads(line)
        key=(row["pool"],row["scene"],row["method"])
        assert key not in seen
        seen.add(key)
expected=set()
with part.open("a",encoding="utf8") as f:
    def add(key,content):
        if key in seen:raise RuntimeError("duplicate attempt")
        pool,scene,m=key
        row=dict(content,pool=pool,scene=scene,method=m)
        print(json.dumps(row,allow_nan=False,default=ev.encode),file=f,flush=True)
        os.fsync(f.fileno())
        seen.add(key)
        print(*key,row.get("reason","ok"),flush=True)
    failed=("parcel",last["scene"],"v7_old")
    if failed not in seen:
        add(failed,dict(reason="exception:IndexError_empty_percentile",evidence="held.err"))
    def score(pool,scene,data,truth):
        for m in methods:
            key=pool,scene,m
            expected.add(key)
            if key in seen:continue
            try:
                row,=ev.sizes(scene,data,truth,[m])
            except Exception as exc:
                traceback.print_exc()
                row=dict(reason="exception:"+type(exc).__name__)
            add(key,row)
    for pool,path in ev.cases(True):
        scene=path.stem if pool=="mosd" else path.parent.name
        keys={(pool,scene,m) for m in methods}
        expected.update(keys)
        if keys<=seen:continue
        assert pool=="parcel"
        try:
            data,truth=ev.parcel.load(path)
        except (ValueError,KeyError,AssertionError,IndexError) as exc:
            for key in sorted(keys-seen):add(key,dict(reason="input:"+str(exc)))
            continue
        score(pool,scene,data,truth)
    # At freeze the teammate kit contained no captures. Use the five
    # predeclared history folders (4 clean and 1 cropped) only.
    assert not any((ev.FIELD/"captures").iterdir())
    for pool,scene,data,truth in field.cases(ROOT,True):
        score(pool,scene,data,truth)
assert seen==expected,(seen-expected,expected-seen)
verify()
with (OUT/"held.ok").open("x") as f:
    json.dump(dict(time=time.strftime("%Y-%m-%dT%H:%M:%S%z"),count=len(seen),original=sha(orig),
                   continued=sha(part),resume_manifest=sha(control)),f,indent=2)
print("Completed",len(seen),"unique evaluations")

