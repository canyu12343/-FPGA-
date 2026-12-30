"""Local paired-height replay with independent source and output roots.

Only explicit --grade can connect the three custodial plans, and only
after a successful, separately sealed prediction. No estimator imports.
"""
from argparse import ArgumentParser
from contextlib import contextmanager
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[3]
V = "verification/v20_verify"
OUT = ".sim_out/v20"
WARP = OUT + "/optical_warp"
A = WARP + "/prediction_constrained01"
PROFILE = "verification/v10_verify/qualified_octet.json"
A_TRIAL = "2477b134f6bdeb3565171852e7855e9a6d65ed6e8c7fac6f663ee23665a45bd7"
A_RESULT = "6378ad0d2f7887b1cbede11c2209c95f4310f4d262f77049498aab0eea27eef2"
SETUP = "0148437aebb66383410bd897274330b42dbcb780c2696fa12b8f599167687fb9"
ROSTER = "39a54cdf60e01786acfb05320c5c5966a90d9048f7602e55ca0871e9a0f7c463"
EXTRA = ("material_set/recipe.py", "material_set/radiance.py", "material_set/stage.py",
         "shift_set/shift_stage.py", "shift_set/shift_motion.py")
PAIRED = ("contract.py", "generate.py", "lift.py", "predict_height.py", "score_height.py")
HELPERS = "26591cabd101bf111d8021a03e0fd0a2dce8844f150115b2371d67871dc4d395"
SNAPSHOT = "d79ab20cb58bc79cc03efe16cf73407375cb0235"
COMMITS = {"software/host_pc/geometry_v11/"+name: rev for name, rev in {
    "optics/anchor.py": "188bc52d512a2e3fdcdec130b2cefd3c84cb91a6",
    "optics/bootstrap.py": "daf3c67d0a869ad2cf4112c955f2724216c2d185",
    "v19/acquire.py": "0a5ec135b9bae95fc0aee9136ce69afc44b8e75d",
    "v19/track_seed.py": "3d7c21192e4f77a0974b5ec57538c7d211116e18",
    "v19/tracked_motion.py": "3392d9622ce4070790d0094a121871d7e3512142",
}.items()}
SLOTS = {"shift_walk": 4, "material_mid": 12, "material_ready": 12}
ROWS = {f"{key}_{i}.json" for key, n in SLOTS.items() for i in range(n//4)}
# assess.evaluate imports these only after verified() and original_rows().
# They stay out of the isolated estimator until B has been independently sealed.
GRADE_FILES = [V+"/"+n+".py" for n in (
    "material_set/material_predict", "faceprint/print_predict", "faceprint/print_grade",
    "lens_turn/lens_predict", "lens_turn/lens_grade", "lens_turn/optics_run",
    "lens_turn/cartons")] + ["software/host_pc/geometry_v11/v20/"+n+".py" for n in (
        "cascade", "continuous", "envelope", "joint_turns", "link", "turns", "wire_native")]
GRADE_DIGEST = "b9846e4ddc5a72119e8aee6b3a47471d9b5035731ccf64360e0e6c94ef7806e9"

# constrained.predict.sources records Python under software/host_pc and a
# short verifier allowlist. Imports also touch three protocol modules outside
# that tree and hash eight C++ sources when naming optional DLLs. Pin the
# original Git blobs separately; do not expand the predictor's search path.
IMPORTS = {
    "verification/teammate_field_kit/verify_dataset_integrity.py": "30d0123bb58a4e2e4c83787d37dbcf221b29c1c9605231c3f0572712be8a14ff",
    "verification/sim_python/calib_and_lut.py": "227116c47dec64fb818e21cfb70449b4f46d2a5a36da7bcc333ceb404a1f8a8e",
    "verification/sim_python/udp_loopback_sim.py": "00b3822e8745bdf3b47d276e7bcd6f013a6a336911b0eb10e8d9012c4df9065e",
    "software/host_pc/geometry_v10/q6_regions.cpp": "aaab7eaa9939f84b077896cddb790c430009b2570dd29b7e8be1c397e3485a39",
    "software/host_pc/geometry_v10/box_native_v10.cpp": "192ed85e28c53ab7faf7a2432644367faa6264e70b45aae63c0d60ff687c34ef",
    "software/host_pc/geometry_v11/calibrated_grid.cpp": "696bf6c99b6ccc30ec373de029c66d142613b16e8a102e25e6b012e329fbeda7",
    "software/host_pc/geometry_v11/parcel_kernel.cpp": "edba5c19a776e1f1367c23af8f72bc032cb91ec04ff292e3e8eb3473a44414ff",
    "software/host_pc/geometry_v11/optics/rays.cpp": "319eb305ffd19265feb8e08fc11eee146e2cdaf344cb365b687d0118f5d63392",
    "software/host_pc/geometry_v11/optical_table.cpp": "8aa035b199e3dd5f2a70408123ff3b48384f0cd247be3bbd033d640e9d421d7c",
    "software/host_pc/geometry_v11/v19/burst_fast.cpp": "c6b32b51549581abdb3398ec4fb42b7f475f262d51a248416cf905f0ca2e402f",
    "software/host_pc/geometry_v11/v19/tracked_kernel.cpp": "b8c06c27723b6ae0af5097fa5bffa730c45d4bd5a393ffa811bd4135f11ee878",
}


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def direct(root, name):
    require(all(re.fullmatch(r"[a-zA-Z0-9_.-]+", p) and p not in (".", "..")
                for p in name.split("/")), "unsafe relative path")
    path = root/name
    require(not path.is_symlink() and path.resolve() == path, "indirect path")
    return path


def digest(path):
    h = sha256()
    with path.open("rb") as src:
        for block in iter(lambda: src.read(128*1024), b""):
            h.update(block)
    return h.hexdigest()


def metadata(root, name, seal=None):
    path = direct(root, name)
    require(path.is_file() and path.stat().st_size < 262144, "metadata limit "+name)
    raw = path.read_bytes()
    require(seal is None or sha256(raw).hexdigest() == seal, "metadata digest "+name)
    return json.loads(raw)


def source(root, name, expected, *, historical=False):
    path = direct(root, name)
    body = path.read_bytes() if path.is_file() else None
    if historical and (body is None or sha256(body).hexdigest() != expected):
        # Binary output only. Neither checkout filters nor CRLF conversion.
        env = dict(os.environ, GIT_NO_LAZY_FETCH="1", GIT_TERMINAL_PROMPT="0")
        body = subprocess.check_output(
            ["git", "--no-optional-locks", "--no-replace-objects", "-C", str(root),
             "cat-file", "blob", COMMITS.get(name, SNAPSHOT)+":"+name], env=env)
    require(body is not None and sha256(body).hexdigest() == expected, "source digest "+name)
    return body


def sources(root, *, historical=False):
    manifest = metadata(root, A+"/manifest.json", A_TRIAL)
    versions = manifest["versions"]
    require(len(versions) == 229 and set(COMMITS) <= set(versions)
            and set(manifest["suites"]) == set(SLOTS), "wrong source set")
    copied = {name: source(root, name, seal, historical=historical)
              for name, seal in versions.items()}
    extras = [V+"/"+n for n in EXTRA] + [V+"/paired_lift/"+n for n in PAIRED]
    for name in extras:
        copied[name] = direct(root, name).read_bytes()
    require(sha256(b"".join(sha256(copied[n]).digest() for n in extras)).hexdigest() == HELPERS,
            "paired helper digest")
    setup = metadata(root, WARP+"/optics/setup.json", SETUP)
    for name, seal in setup["code"].items():
        if not name.startswith(OUT+"/"):
            copied[name] = source(root, name, seal)
    profile = metadata(root, PROFILE, ROSTER)
    hardware = set(profile["recipe"]["files"])
    hardware = {name for name in hardware if Path(name).name not in
                {"championship_v6_wrap.v", "udp_v5_framer.v", "static_pair_accum_v6.v"}}
    hardware.update(["fpga_core/sgm_min_octet_v9.v", "fpga_core/sgm_local_curve_v9.v",
                     "pds_championship/hd_timing_v20.v"])
    hardware.update("fpga_sys/"+s+".v" for s in (
        "hd_depth_path_v20", "hd_dvp_rows_v20", "hd_ingress_v20", "pair_timestamp_v6",
        "hd_grid_guard_v20"))
    hardware.update("pds_board_vga64/contest_v20/osh4_"+s+"_v20.v" for s in
                    ("crc40", "mac", "stream"))
    for name in [PROFILE, *sorted("hardware/"+p for p in hardware)]:
        copied[name] = direct(root, name).read_bytes()
    return copied


def put(path, data):
    """Exclusive creation. A resume may reuse only byte-identical content."""
    path.parent.mkdir(parents=True, exist_ok=True)
    if path.exists():
        require(path.is_file() and path.read_bytes() == data, "existing file differs "+path.name)
        return
    with path.open("xb") as out:
        out.write(data)


def attach(origin, dest, name, *, link=False):
    src, dst = direct(origin, name), direct(dest, name)
    require(src.is_file(), "missing "+name)
    if not link:
        require(src.stat().st_size < 1024**2, "unexpected companion size")
        put(dst, src.read_bytes())
    elif dst.exists():
        require(dst.samefile(src), "foreign input "+name)
    else:
        dst.parent.mkdir(parents=True, exist_ok=True)
        os.link(src, dst)


def fixture(origin, dest):
    """Exact public dependencies consumed by trial.verify and target.model."""
    setup = metadata(origin, WARP+"/optics/setup.json", SETUP)
    for name in (A+"/manifest.json", WARP+"/optics/setup.json",
                 OUT+"/geometry/calibration/analytic02/review.json",
                 OUT+"/geometry/calibration/analytic02/candidate_q4_le.bin"):
        attach(origin, dest, name)
    for name, seal in setup["code"].items():
        if name.startswith(OUT+"/"):
            metadata(origin, name, seal)
            attach(origin, dest, name)
    for kind, table in (("obj", "model"), ("src", "sources")):
        rows = metadata(dest, WARP+"/fit/"+table+".json")
        for name in (rows if kind == "obj" else rows["sources"]):
            require("/" not in name and name.endswith(".o" if kind == "obj" else ".v"),
                    "unexpected fixture entry")
            attach(origin, dest, WARP+"/fit/"+kind+"/"+name, link=True)
    for name in ("trial.exe", "pairs.bin", "packets.bin"):
        attach(origin, dest, WARP+"/optics/"+name, link=True)


def verify(root):
    frozen = sources(root)
    actual = {p.relative_to(root).as_posix() for prefix in ("software", "verification", "hardware")
              for p in direct(root, prefix).rglob("*") if p.is_file()}
    require(actual == set(frozen), "unexpected files in isolated source tree")
    seals = {name: sha256(data).hexdigest() for name, data in frozen.items()}
    require(metadata(root, "sources.json") == seals, "isolated tree changed")


def prepare(origin, root):
    files = sources(origin, historical=True)
    for name, body in files.items():
        put(direct(root, name), body)
    fixture(origin, root)
    seals = {name: sha256(body).hexdigest() for name, body in files.items()}
    put(direct(root, "sources.json"), json.dumps(seals, sort_keys=True).encode())
    verify(root)


def grade_files(root):
    rows = {name: direct(root, name).read_bytes() for name in GRADE_FILES}
    require(sha256(b"".join(sha256(body).digest() for body in rows.values())).hexdigest()
            == GRADE_DIGEST, "grade helper digest")
    return rows


def folder(code):
    require(re.fullmatch(r"[0-9]{2}", code), "two-digit experiment code required")
    return OUT+"/paired_lift/"+code


def inputs(origin, root, code, seal):
    prefix = folder(code)
    catalogue = metadata(origin, prefix+"/catalogue.json", seal)
    require(catalogue["code"] == code and catalogue["synthetic"] is True
            and catalogue["physical"] is catalogue["blind"] is False
            and set(catalogue["receipts"]) == set(SLOTS), "wrong input catalogue")
    for key, n in SLOTS.items():
        base = prefix+"/"+key+"/"
        receipt = metadata(origin, base+"receipts.json", catalogue["receipts"][key])
        require(len(receipt["seals"]) == n, "slot count")
        for name in ("start.json", "receipts.json", "packets.bin"):
            attach(origin, root, base+name)
        for i in range(n):
            slot = base+f"slot{i:02d}/"
            for name in ("seal.json", "data.json", "sim.log", "packets.bin", "pairs.bin", "stream.bin"):
                attach(origin, root, slot+name, link=name in ("pairs.bin", "stream.bin"))
    attach(origin, root, prefix+"/catalogue.json")


def sealed(root, code, seal):
    """No control schedules or diagnostics may be accessed before this check."""
    base = folder(code)
    pred = base+"/prediction/"
    meta = metadata(root, pred+"manifest.json", seal)
    require(meta["code"] == code and meta["controls"] == A_TRIAL and meta["synthetic"] is True
            and meta["experiment"] == "paired-height-500-v1" and meta["publishable"] is False
            and meta["physical"] is meta["blind"] is meta["accuracy_verified"] is False
            and meta["versions"] == {k:digest(direct(root, V+"/paired_lift/"+k)) for k in PAIRED}
            and set(meta["files"]) == ROWS, "invalid prediction scope")
    book = metadata(root, base+"/catalogue.json", meta["catalogue"])
    require(book["code"] == code and set(book["receipts"]) == set(SLOTS)
            and book["synthetic"] is True and book["blind"] is book["physical"] is False,
            "wrong sealed catalogue")
    for name in ROWS:
        require(digest(direct(root, pred+name)) == meta["files"][name], "prediction changed")


def controls(origin, root):
    """Only called after the raised prediction is sealed."""
    original = metadata(root, A+"/manifest.json", A_TRIAL)
    for name, sha in [*original["trials"], ("diagnostics.json", A_RESULT)]:
        require(digest(direct(origin, A+"/"+name)) == sha, "control changed")
        attach(origin, root, A+"/"+name)
    for key, n in SLOTS.items():
        shifted = key == "shift_walk"
        base = WARP+"/"+("material_shift_walk" if shifted else key)+"/"
        for name in ("start.json", "packets.bin", "receipts_0.json" if shifted else "receipts.json"):
            attach(origin, root, base+name)
        for i in range(n):
            for name in ("seal.json", "data.json"):
                attach(origin, root, base+f"slot{i:02d}/"+name)


@contextmanager
def linked(origin, root, names):
    """Exclusive, temporary file links. Never overwrite or remove preexisting paths."""
    created = []
    try:
        for name in names:
            src, dst = (direct(place, name) for place in (origin, root))
            dst.parent.mkdir(parents=True, exist_ok=True)
            os.link(src, dst)
            created.append((src, dst))
        yield
    finally:
        for src, dst in reversed(created):
            if not dst.is_symlink() and dst.resolve() == dst and dst.samefile(src):
                dst.unlink()


def grade(origin, root, code, seal):
    receipt = direct(root, "sealed_prediction.sha256")
    require(receipt.read_bytes() == seal.encode("ascii")
            and not direct(root, folder(code)+"/score.json").exists(), "unsealed or scored")
    sealed(root, code, seal)
    controls(origin, root)
    helpers = grade_files(origin)
    with linked(origin, root, helpers):
        grade_files(root)
        # These fixed paths are opaque to this tool. Only score_height.py
        # reads them, after rechecking the held decision for every group.
        plans = (WARP+"/"+name for name in ("material_shift_walk/truth/sealed.json",
                 "material_mid/custody/plan.json", "material_ready/custody/plan.json"))
        with linked(origin, root, plans):
            child(root, "score_height.py", code, seal)
        grade_files(root)
    verify(root)
    sealed(root, code, seal)
    print("verified score", digest(direct(root, folder(code)+"/score.json")))


@contextmanager
def import_files(origin, root):
    """Supply only the missing imports for one isolated process."""
    created = []
    try:
        for name, expected in IMPORTS.items():
            data = source(origin, name, expected, historical=True)
            path = direct(root, name)
            path.parent.mkdir(parents=True, exist_ok=True)
            with path.open("xb") as f:
                created.append((path, expected))
                f.write(data)
            require(digest(path) == expected, "altered import")
        yield
    finally:
        altered = []
        for path, expected in reversed(created):
            if path.is_symlink() or path.resolve() != path or not path.is_file() or digest(path) != expected:
                altered.append(path.name)
            else:
                path.unlink()
        require(not altered, "isolated import changed: "+str(altered))


def child(root, script, code, seal):
    env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1")
    for key in ("PYTHONPATH", "PYTHONHOME", "PYTHONSTARTUP"):
        env.pop(key, None)
    for key in ("OMP_NUM_THREADS", "MKL_NUM_THREADS", "OPENBLAS_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
        env[key] = "1"
    path = direct(root, V+"/paired_lift/"+script)
    with import_files(ROOT, root):
        subprocess.run([sys.executable, "-B", "-X", "utf8", path, code, seal],
                       cwd=root, env=env, check=True)


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("code")
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--check", action="store_true")
    group.add_argument("--prepare", action="store_true")
    group.add_argument("--predict", metavar="CATALOGUE_SHA256")
    group.add_argument("--grade", metavar="PREDICTION_SHA256")
    args = parser.parse_args()
    code = args.code
    prefix = folder(code)
    root = direct(ROOT, OUT+"/frozen_solver/"+code)
    if args.check:
        files = sources(ROOT, historical=True)
        for name, expected in IMPORTS.items():
            source(ROOT, name, expected, historical=True)
        print("verified 229 signed estimator files, total sources", len(files),
              "grade-only helpers", len(grade_files(ROOT)), "import-only dependencies", len(IMPORTS))
    elif args.prepare:
        prepare(ROOT, root)
        print("verified isolated root", root)
    else:
        verify(root)
        receipt = direct(root, "sealed_prediction.sha256")
        if args.predict is not None:
            require(not direct(root, prefix+"/prediction").exists() and not receipt.exists(),
                    "existing prediction")
            inputs(ROOT, root, code, args.predict)
            child(root, "predict_height.py", code, args.predict)
            verify(root)
            seal = digest(direct(root, prefix+"/prediction/manifest.json"))
            sealed(root, code, seal)
            put(receipt, seal.encode("ascii"))
            print("verified prediction", seal)
        else:
            grade(ROOT, root, code, args.grade)


if __name__ == "__main__":
    main()
