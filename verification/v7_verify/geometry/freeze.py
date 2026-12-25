"""Single-use, read-only inputs. Source snapshot, evaluation parameters and input hashes."""
import hashlib,json,shutil,sys,time,os
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3]
OUT=ROOT/"board_test_kit/results_v7/external_geo_01"
SNAP=OUT/"frozen"
EXT=ROOT/"datasets_external"
SEEDS=[20261227,20261229]


def sha(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def inputs():
    yield EXT/"inspect_datasets.py"
    for split,count in (("learn",17),("test",16)):
        for i in range(count):yield EXT/"mOSD"/split/f"{split}{i}.pcd"
    for parent in (EXT/"CubeRefine-R-CNN/data",EXT/"parcel3d_sample"):
        for ann in sorted(parent.glob("*/*/annotations.json")):
            yield ann
            yield ann.parent/"model/model.obj"
    yield ROOT/"verification/teammate_field_kit/CAPTURE_AUDIT_REPORT.md"
    for p in sorted((ROOT/"verification/teammate_field_kit/captures").rglob("*")):
        if p.is_file():yield p
    old=ROOT/"verification/board_test_kit/results"
    yield old/"03_calib_pairs/calib_real.json"
    for key in ("231725","232744","233052","234313","233701"):
        folder,=(old/"04_real_boxes").glob("*_"+key)
        yield folder/"meta.json"
        for eye in "LR":
            for i in range(8):yield folder/f"{eye}_{i:02d}.png"
    yield OUT/"original/metrology_initial.py"
    for log in ("base.jsonl","dev4.jsonl","wall_dev.jsonl"):yield OUT/log
    for seed in SEEDS:
        yield ROOT/f"board_test_kit/results_v7/blind_20261219_104740_054/unseen_frozen_v7_seed{seed}_scenes.csv"


def freeze():
    SNAP.mkdir()
    for d in ("software/host_pc","verification/sim_python","verification/v7_verify/geometry"):
        (SNAP/d).mkdir(parents=True)
        for p in (ROOT/d).glob("*.py"):
            shutil.copyfile(p,SNAP/d/p.name)
    manifest=dict(frozen=time.strftime("%Y-%m-%d %H:%M:%S %z"),sources={
        p.relative_to(SNAP).as_posix():sha(p) for p in sorted(SNAP.rglob("*.py"))},
        inputs={p.relative_to(ROOT).as_posix():sha(p) for p in inputs()},
        contract=dict(seeds=SEEDS,count_per_distance=100,resolution=[1280,720],D=96,frac=6,
                      limits_pct=[1.,1.5,2.,3.],baseline_render_mm=30.4,
                      mosd_band_mm=6,baseline="base",candidate="dev4",
                      regression="same scene key, per seed and distance compare pass counts, no exclusions"))
    m=OUT/"freeze.json"
    m.write_text(json.dumps(manifest,indent=2),encoding="utf8")
    (OUT/"freeze.sha256").write_text(sha(m),encoding="ascii")
    print(sha(m))


def verify():
    m=OUT/"freeze.json"
    if sha(m)!=(OUT/"freeze.sha256").read_text():raise RuntimeError("freeze changed")
    manifest=json.loads(m.read_text())
    for label,base in (("sources",SNAP),("inputs",ROOT)):
        for rel,digest in manifest[label].items():
            if sha(base/rel)!=digest:raise RuntimeError("hash mismatch "+rel)
    if set(manifest["inputs"])!={p.relative_to(ROOT).as_posix() for p in inputs()}:
        raise RuntimeError("input membership changed")


if __name__=="__main__":
    if sys.argv[1]=="freeze":freeze()
    verify()
    if sys.argv[1]=="external":
        os.environ["GEO_DATA"]=str(ROOT)
        sys.path.insert(0,str(SNAP/"verification/v7_verify/geometry"))
        import evaluate
        evaluate.run("held",["joint_H","v7_old","v7_new"],held=True)
        verify()
        (OUT/"held.ok").write_text("verified")

