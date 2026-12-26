"""Fixed-stride bounded gather and exact restoration for the PG200 receiver."""
import ctypes as c
from functools import lru_cache
import hashlib
import os
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve()
CPP = HERE.with_name("collect.cpp")
TARGET = HERE.parents[4]/".sim_out/v19/native"
LIBRARY = TARGET/("collect_"+hashlib.sha256(CPP.read_bytes()).hexdigest()[:20]+".dll")
TAG = LIBRARY.with_suffix(".sha256")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def version():
    if not (LIBRARY.resolve() == LIBRARY and TAG.resolve() == TAG and LIBRARY.is_file()
            and TAG.is_file() and TAG.read_text("ascii").strip() == digest(LIBRARY)):
        raise ValueError("build and check the V19 gather library")
    return dict(cpp=digest(CPP), interface=digest(HERE), library=digest(LIBRARY))


@lru_cache(maxsize=1)
def connect():
    version()
    lib = c.CDLL(str(LIBRARY))
    p, n = c.c_void_p, c.c_uint
    lib.pg_restore.argtypes = [p, n]*3
    lib.pg_restore.restype = c.c_int
    lib.pg_restore_summary.argtypes = [p, n]*4
    lib.pg_restore_summary.restype = c.c_int
    lib.pg_span.argtypes = [p, n, c.c_char_p, n, c.c_double, c.c_double]+[p, n]*3
    lib.pg_span.restype = n
    return lib


def build():
    if not (os.name == "nt" and c.sizeof(c.c_void_p) == 8 and TARGET.resolve() == TARGET):
        raise RuntimeError("verified Windows x64 toolchain required")
    TARGET.mkdir(parents=True, exist_ok=True)
    if not LIBRARY.exists() and not TAG.exists():
        compiler = Path(os.getenv("PG200_MINGW", "D:/computer/mingw64/bin"))/"g++.exe"
        with tempfile.TemporaryDirectory(dir=TARGET) as temp:
            dll = Path(temp)/LIBRARY.name
            subprocess.run([compiler, "-std=c++17", "-O3", "-Wall", "-Wextra", "-Werror",
                            "-static", "-shared", "-Wl,--no-insert-timestamp", CPP, "-o", dll],
                           check=True, timeout=180, creationflags=subprocess.CREATE_NO_WINDOW)
            dll.rename(LIBRARY)
            with TAG.open("x", encoding="ascii") as f:
                f.write(digest(LIBRARY)+"\n")
    connect()
    print("verified", LIBRARY.name, version()["library"])


if __name__ == "__main__":
    build()
