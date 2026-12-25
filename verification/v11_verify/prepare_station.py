"""Local preparation for the Windows operator shortcut. Never opens a camera or socket."""
from live_binding import current,mi
from geometry_v10 import input_v10,box_native_v10,q6_regions,q6_witness
from geometry_v11 import face_native,grid_cache,table_native,radiometry,parcel_native,crease_native,island_native,wall_native,support_vote,corner_native
from geometry_v11 import surface_native,line_native
import contest_native_v9
import argparse,os,shutil
from pathlib import Path


def prepare(kernels_only=False):
    if not kernels_only:current()
    # Build absent modules. Existing binaries must match their saved file
    # digests. A present but damaged module is an error, never overwritten.
    parts=(contest_native_v9,input_v10,mi,q6_regions,q6_witness,grid_cache,table_native,box_native_v10,face_native,radiometry,parcel_native,crease_native,island_native,wall_native,support_vote,corner_native,
           surface_native,line_native)
    maybe=os.environ.get("PG200_MINGW")
    if maybe:
        exe=(Path(maybe)/"g++.exe").resolve()
        if not exe.is_file():raise ValueError("set PG200_MINGW to the MinGW-w64 bin directory")
        os.environ["PATH"]=str(exe.parent)+os.pathsep+os.environ.get("PATH","")
    else:
        exe=contest_native_v9.COMPILER
        if not exe.is_file():exe=Path(shutil.which("g++.exe") or exe)
    for part in parts:
        part.COMPILER=exe
        part.build()
    mi.version()
    q6_regions.loaded()
    q6_witness.loaded()
    contest_native_v9.library()
    if not all(part.attach() for part in (grid_cache,table_native,box_native_v10,face_native,radiometry,parcel_native,crease_native,island_native,wall_native,support_vote,corner_native,
                                             surface_native,line_native)):
        raise RuntimeError("Missing geometry kernels")
    if kernels_only:print("Local readers and geometry kernels ready. No camera or hardware claim.")
    else:print("Ready to receive the active optical profile. No test packets were sent.")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--kernels-only",action="store_true",help="Prepare before the first download")
    prepare(parser.parse_args().kernels_only)
