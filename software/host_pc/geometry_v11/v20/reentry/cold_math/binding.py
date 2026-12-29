"""Source-bound, local-only Windows build. No runtime compilation."""
from hashlib import sha256
from pathlib import Path
import os
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
BASE = HERE.parents[2]
ROOT = HERE.parents[5]
OUTPUT = ROOT/".sim_out/v20/nomination_native"
COMPILER = Path("D:/computer/mingw64/bin/g++.exe")
FLAGS = ("-std=c++17", "-O3", "-Wall", "-Wextra", "-Werror", "-static", "-shared",
         "-fno-fast-math", "-ffp-contract=off", "-Wl,--no-insert-timestamp")
SOURCES = (HERE/"point_rows.cpp", HERE/"strip_rows.cpp", HERE/"tile_votes.cpp")
MATCH = (BASE/"v19/cold_scan.cpp", BASE/"v19/cold_sides.py", BASE/"optics/anchor.py",
         BASE/"optics/projective.py", HERE/"adapters.py", HERE/"binding.py", HERE/"__init__.py",
         HERE/"tiles.py", HERE.parent/"ground.py", BASE/"field_support.py")


def digest(path):
    return sha256(path.read_bytes()).hexdigest()


def artifacts():
    h = sha256(" ".join(FLAGS).encode("ascii"))
    for f in (*SOURCES, *MATCH):
        if f.resolve() != f or f.is_symlink():
            raise RuntimeError("redirected_nomination_source")
        h.update(bytes.fromhex(digest(f)))
    path = OUTPUT/("math_"+h.hexdigest()[:24]+".dll")
    stamp = path.with_suffix(".sha256")
    for f in (path, stamp):
        if f.resolve() != f or f.is_symlink():
            raise RuntimeError("redirected_nomination_output")
    return path, stamp


def build():
    if os.name != "nt" or not COMPILER.is_file():
        raise RuntimeError("Windows x64 MinGW toolchain missing")
    path, stamp = artifacts()
    if path.exists() or stamp.exists():
        if not path.is_file() or not stamp.is_file() or digest(path) != stamp.read_text("ascii").strip():
            raise RuntimeError("incomplete_nomination_build")
        return path
    OUTPUT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=OUTPUT) as temp:
        obj = Path(temp)/path.name
        cmd = [COMPILER, *FLAGS, "-I", BASE/"v19", *SOURCES, "-o", obj]
        subprocess.run(cmd, check=True, timeout=90, cwd=temp,
                       env=dict(os.environ, TMP=temp, TEMP=temp, TMPDIR=temp),
                       creationflags=subprocess.CREATE_NO_WINDOW)
        if artifacts() != (path, stamp):
            raise RuntimeError("changed_nomination_source")
        sha = digest(obj)
        obj.rename(path)
        with stamp.open("x", encoding="ascii") as dest:
            dest.write(sha+"\n")
    return path


if __name__ == "__main__":
    dll = build()
    print("BUILT", dll.name, digest(dll))
