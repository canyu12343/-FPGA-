"""Immutable seven-byte to LIVE projection for prevalidated HD diagnostics."""

import ctypes as ct
from functools import lru_cache
import os
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

import numpy as np
from .. import wire, wire_native as cache
from ..trackproof.packed import LAYOUT

SOURCE = Path(__file__).with_name("project.cpp").resolve()


def names():
    dll = cache.TARGET / ("project7_" + cache.digest(SOURCE)[:20] + ".dll")
    return dll, dll.with_suffix(".sha256")


def build():
    if (
        os.name != "nt"
        or ct.sizeof(ct.c_void_p) != 8
        or cache.TARGET.resolve() != cache.TARGET
    ):
        raise RuntimeError("win64 local cache required")
    dll, tag = names()
    dll.parent.mkdir(parents=True, exist_ok=True)
    if not dll.exists() and not tag.exists():
        compiler = Path(os.getenv("PG200_MINGW", "D:/computer/mingw64/bin")) / "g++.exe"
        with TemporaryDirectory(dir=dll.parent) as tmp:
            temp = Path(tmp) / dll.name
            subprocess.run(
                [
                    compiler,
                    "-std=c++17",
                    "-O3",
                    "-Wall",
                    "-Wextra",
                    "-Werror",
                    "-static",
                    "-shared",
                    "-Wl,--no-insert-timestamp",
                    SOURCE,
                    "-o",
                    temp,
                ],
                timeout=90,
                check=True,
                creationflags=subprocess.CREATE_NO_WINDOW,
            )
            if names()[0] != dll:
                raise RuntimeError("projection_changed")
            temp.rename(dll)
            with tag.open("x", encoding="ascii") as fp:
                fp.write(cache.digest(dll) + "\n")
    check()
    project = connect()
    if project is None:
        raise RuntimeError("unusable_dll")
    return cache.digest(dll)


def check():
    dll, tag = names()
    if not (
        os.name == "nt"
        and ct.sizeof(ct.c_void_p) == 8
        and dll.resolve() == dll
        and tag.resolve() == tag
        and dll.is_file()
        and tag.is_file()
        and cache.digest(dll) == tag.read_text(encoding="ascii").strip()
    ):
        raise RuntimeError("missing_or_changed_project7")
    return cache.digest(dll)


@lru_cache(maxsize=1)
def connect():
    check()
    proc = ct.CDLL(str(names()[0])).project7
    p, u = ct.c_void_p, ct.c_uint32
    proc.argtypes = [ct.c_char_p, u, p, p, p, p, u, p, u]
    proc.restype = ct.c_int
    return proc


def convert(data):
    if (
        type(data) is not bytes
        or len(data) != 1280 * 720 * 7
        or wire.DTYPE != LAYOUT
        or wire.CONF_LIVE != 0x92
    ):
        raise ValueError("invalid_immutable_input")
    shape = (720, 1280)
    fields = [np.empty(shape, k) for k in ("<u2", "u1", "?", "u1")]
    totals = (ct.c_uint32 * 2)()
    status = connect()(
        data,
        len(data),
        *(a.ctypes.data for a in fields),
        1280 * 720,
        totals,
        len(totals)
    )
    if status == 1:
        raise ValueError("illegal_code")
    if status:
        raise RuntimeError("project7_ABI")
    for a in fields:
        a.flags.writeable = False
    return (*fields, *totals)
