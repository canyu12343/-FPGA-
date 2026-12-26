"""Explicit local preparation. No compilation during live measurement."""
import ctypes as ct
import os
from pathlib import Path
import subprocess
from uuid import uuid4


def _require(ok, reason):
    if not ok:
        raise RuntimeError(reason)


def build(compiler):
    """Build or verify, without touching the caller's environment or search path."""
    from geometry_v11.v19 import cold_kernel as kernel

    _require(os.name == "nt" and ct.sizeof(ct.c_void_p) == 8, "local build requires Windows x64")
    compiler = Path(compiler)
    _require(compiler.is_absolute() and compiler.is_file(), "absolute compiler path required")
    root = Path(__file__).resolve().parents[2]
    folder = kernel.OUTPUT
    _require(folder.resolve() == folder == root/".sim_out/v19/cold_native", "unexpected output path")
    folder.mkdir(parents=True, exist_ok=True)
    path, stamp = kernel.paths()
    if not path.exists() and not stamp.exists():
        _require(path.resolve() == path and stamp.resolve() == stamp and
                 not (path.is_symlink() or stamp.is_symlink()), "redirected kernel")
        stage = folder/("build_"+uuid4().hex+".dll")
        env = dict(os.environ, TMPDIR=str(folder), TMP=str(folder), TEMP=str(folder))
        subprocess.run([compiler, *kernel.FLAGS, kernel.SOURCE, "-o", stage], cwd=folder,
                       env=env, check=True, creationflags=subprocess.CREATE_NO_WINDOW, timeout=90)
        _require(kernel.paths() == (path, stamp), "source changed during compilation")
        _require(stage.resolve() == stage and stage.is_file(), "invalid temporary build")
        tag = kernel.digest(stage)
        stage.rename(path)
        with stamp.open("x", encoding="ascii") as f:
            f.write(tag+"\n")
    kernel.library.cache_clear()
    _require(kernel.library() is not None, "cold kernel unavailable")
    return path


def main():
    import sys
    import metric_runtime
    metric_runtime.single_worker()
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"software/host_pc"))
    from geometry_v11.v19 import cold_kernel as kernel
    path = build(Path("D:/computer/mingw64/bin/g++.exe"))
    print("cold kernel", path.name, kernel.digest(path), "source", kernel.digest(kernel.SOURCE))


if __name__ == "__main__":
    main()
