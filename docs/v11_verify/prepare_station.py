"""Local preparation for the Windows operator shortcut. Never opens a camera or socket."""
from live_binding import current,mi
from geometry_v10 import input_v10,box_native_v10
from geometry_v11 import face_native,grid_cache,table_native


def prepare():
    current()
    # Build absent modules. Existing binaries must match their saved file
    # digests. A present but damaged module is an error, never overwritten.
    for part in (input_v10,mi,grid_cache,table_native,box_native_v10,face_native):
        part.build()
    mi.version()
    if not all(part.attach() for part in (grid_cache,table_native,box_native_v10,face_native)):
        raise RuntimeError("Missing geometry kernels")
    print("Ready to receive the active optical profile. No test packets were sent.")


if __name__=="__main__":prepare()
