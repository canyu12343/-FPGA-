"""Compile the optional V19 differential kernels without modifying the working code."""
from __future__ import annotations

import json


def load(compile_if_missing=False):
    from geometry_v11.v19 import fast_track

    if compile_if_missing:
        fast_track.build()
    kernels = fast_track.connect()
    if kernels is None:
        raise RuntimeError("build the matching DLL with fast_track_build.py first")
    return kernels, dict(module=fast_track.MODULE.name, source_sha=fast_track.SOURCE_SHA,
                         flags=list(fast_track.FLAGS),
                         lib_sha=fast_track.STAMP.read_text("ascii").strip())


if __name__ == "__main__":
    from track_limits import restrict
    cpu = restrict()
    import dev_roll  # sets the workspace import path and single-thread limits
    _, hashes = load(compile_if_missing=True)
    print(json.dumps(dict(cpu=cpu, **hashes)))
