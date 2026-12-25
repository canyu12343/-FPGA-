"""Optional, explicitly compiled E99 support estimate. No frame history or calibration fitting."""
import ctypes as C
import os
from pathlib import Path
import subprocess
import tempfile
import math
import numpy as np
from .. import parcel_native as bridge
from ..panels import need
from ..quality import cloud_profile as xyz
from . import surface_slot

SOURCE=Path(__file__).with_suffix(".cpp")
SO=bridge.LOCAL/("cargo_"+bridge.sha(SOURCE)[:20]+".dll")
TAG=SO.with_suffix(".sha256")
LIB=None
REASONS=("ok","missing_support","no_standing_group","ambiguous_sets","insufficient_local_support")


def connect():
    global LIB
    if LIB is not None:return True
    if os.name!="nt" or C.sizeof(C.c_void_p)!=8 or not SO.is_file():
        return False
    need(SO.resolve()==SO and TAG.resolve()==TAG and TAG.is_file() and
         TAG.read_text(encoding="ascii").strip()==bridge.sha(SO),"unverified_cargo")
    lib=C.CDLL(str(SO))
    lib.cargo_v13.argtypes=[C.c_char_p,C.c_int,C.c_double,C.c_double,C.c_int,C.POINTER(C.c_double),C.c_int]
    lib.cargo_v13.restype=C.c_int
    LIB=lib
    return True


def build():
    if os.name != "nt" or C.sizeof(C.c_void_p)!=8:
        raise RuntimeError("Optional kernel requires Windows x64")
    bridge.LOCAL.mkdir(parents=True,exist_ok=True)
    need(bridge.LOCAL.resolve()==bridge.LOCAL, "linked_build_directory")
    if not SO.exists() and not TAG.exists():
        with tempfile.TemporaryDirectory(dir=bridge.LOCAL) as temp:
            path = Path(temp)/SO.name
            args = [bridge.COMPILER,"-std=c++17","-O3","-Wall","-Wextra","-Werror","-static",
                    "-shared","-ffp-contract=off","-Wl,--no-insert-timestamp",SOURCE,"-o",path]
            subprocess.run(args,timeout=120,check=True,creationflags=subprocess.CREATE_NO_WINDOW)
            digest = bridge.sha(path)
            path.rename(SO)
            with TAG.open("x", encoding="ascii") as writer:
                writer.write(digest+"\n")
    need(connect(), "native_unavailable")
    return bridge.sha(SO)


def group(payload, cam, *, within_cell=True):
    """Return the selected ordinal and geometric evidence. Accept no other data."""
    need(isinstance(payload,bytes) and len(payload)==xyz.SIZE,"incomplete_cloud")
    need(connect(),"cargo_not_installed")
    row=(C.c_double*32)()
    status=LIB.cargo_v13(payload,len(payload),cam["fx"],cam["baseline_mm"],int(within_cell),row,len(row))
    need(0<=status<len(REASONS) and all(map(math.isfinite,row)),"invalid_cargo")
    report=dict(available=status==0,cause=REASONS[status],reliable=int(row[0]),cells=int(row[1]))
    if status!=1:
        report["floor"]=dict(votes=int(row[2]),down=row[4:7],height_mm=row[3])
        report["groups"]=int(row[7])
    if status in (0,4):
        report["component"]=dict(window=list(map(int,row[8:12])),count=int(row[12]),
                   height_band_mm=row[13:15],middle_z_mm=row[15])
    if status==0:
        report.update(index=int(row[16]),pixel=list(map(int,row[17:19])),
            rise_mm=row[19],support=int(row[20]),considered=int(row[21]),
            residual_px=row[22],spread_px=row[23])
    return report


def observe(q,c,payload,cam,*,within_cell=True):
    """Read back one record, verify its original Q6 word and exact wire arithmetic."""
    report=group(payload,cam,within_cell=within_cell)
    if report["available"]:
        rec=surface_slot.details(np.frombuffer(payload,xyz.POINT),report["index"],q,c,
                                 xyz.coefficients(cam))
        need(rec["uv"]==report["pixel"],"changed_slot")
        report["record"]=dict(rec,**{k:report[k] for k in
                         ("support","considered","residual_px","spread_px")})
    return report
