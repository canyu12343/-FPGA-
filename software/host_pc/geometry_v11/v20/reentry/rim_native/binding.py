"""Versioned offline build for the opt-in E99 supplementary wall helper."""
from hashlib import sha256
import os
from pathlib import Path
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
if __name__ == "__main__":
    sys.path.insert(0, str(HERE.parents[3]))
from geometry_v11.v20.reentry.cold_math import binding as cold

OUTPUT = cold.ROOT/".sim_out/v20/rim_native"
SOURCE = HERE/"scan.cpp"
MATCH = (HERE/"binding.py", HERE/"__init__.py", HERE/"angles.py", HERE/"scans.py",
         HERE.parent/"parallel_nomination.py", HERE.parent/"fast_rim.py",
         HERE.parent/"rim_seed.py", cold.BASE/"field_corner.py", cold.BASE/"field_edges.py",
         cold.BASE/"joint/lines.py", cold.BASE/"joint/facets.py",
         cold.BASE/"v19/cold_groups.py", cold.BASE/"v19/cold_kernel.py",
         cold.BASE/"v19/track_seed.py", cold.BASE/"v19/cold_seed.py",
         cold.BASE/"optics/bootstrap.py")


def artifacts():
    # Also bind to the exact source set of the original strip and point kernels.
    key = sha256(cold.artifacts()[0].name.encode("ascii"))
    for source in (SOURCE, *MATCH):
        if source.is_symlink() or source.resolve() != source:
            raise RuntimeError("redirected_rim_source")
        key.update(bytes.fromhex(cold.digest(source)))
    path = OUTPUT/("rim_"+key.hexdigest()[:24]+".dll")
    stamp = path.with_suffix(".sha256")
    for f in (path, stamp):
        if f.is_symlink() or f.resolve() != f:
            raise RuntimeError("redirected_rim_output")
    return path, stamp


def checked():
    path, stamp = artifacts()
    if not path.is_file() or not stamp.is_file():
        raise RuntimeError("rim_native_build_missing")
    digest = cold.digest(path)
    if stamp.read_text("ascii").strip() != digest:
        raise RuntimeError("rim_native_digest")
    return path, digest


def build():
    if os.name != "nt" or not cold.COMPILER.is_file():
        raise RuntimeError("Windows x64 MinGW toolchain missing")
    path, stamp = artifacts()
    if path.exists() or stamp.exists():
        return checked()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=OUTPUT) as tmp:
        obj = Path(tmp)/path.name
        cmd = [cold.COMPILER, *cold.FLAGS, "-I", cold.BASE/"v19", SOURCE, "-o", obj]
        subprocess.run(cmd, check=True, timeout=60, cwd=tmp,
                       env=dict(os.environ, TMP=tmp, TEMP=tmp, TMPDIR=tmp),
                       creationflags=subprocess.CREATE_NO_WINDOW)
        if artifacts() != (path, stamp):
            raise RuntimeError("changed_rim_source")
        digest = cold.digest(obj)
        obj.rename(path)
        with stamp.open("x", encoding="ascii") as dst:
            dst.write(digest+"\n")
    return checked()


if __name__ == "__main__":
    file, signature = build()
    print("BUILT", file.name, signature)
