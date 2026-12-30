"""One temporary, local-only, read-only E97 browser check. No user browser."""
import ctypes
from pathlib import Path
import os
import subprocess
import sys
import threading

HERE = Path(__file__).resolve().parent


def room():
    status = (ctypes.c_ulonglong*8)()
    status[0] = ctypes.sizeof(status)
    if (not ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(status))
            or status[2] < 2560*2**20 or status[4] < 7*2**30):
        raise SystemExit("postpone_low_ram")


def test():
    room()
    sys.path.insert(0, str(HERE.parent/"registration"))
    from observations import _Serial
    import studio_batch
    import review_catalog
    from geometry_v11.studio import server
    from unittest.mock import patch
    history = review_catalog.Catalog()
    # Keep every original calibration and packet check. Avoid prefetching
    # the full archive while collecting the registered development catalogue.
    with patch.object(studio_batch, "ThreadPoolExecutor", _Serial):
        history.index()
        history.worker.join(timeout=100)
    state = history.index()
    if state.get("phase") != "ready" or len(history.payload) != 27 or not state.get("v19_digest"):
        raise RuntimeError("development review unavailable")
    positive = next(i for i, (m, _) in enumerate(history.payload) if m.get("v19"))
    empty = next(i for i, (m, _) in enumerate(history.payload) if m["sample"]["partition"] == "empty")
    room()
    with server.Server(None, None, history, 0) as web:
        thread = threading.Thread(target=web.serve_forever, kwargs=dict(poll_interval=.1), daemon=True)
        thread.start()
        try:
            subprocess.run(["node", HERE/"test_edge.cjs", web.origin, str(positive), str(empty)],
                           timeout=100, check=True)
        finally:
            web.shutdown()
            thread.join(timeout=3)


if __name__ == "__main__":
    if sys.argv[1:] != ["--run"] or os.name != "nt" or not sys.dont_write_bytecode:
        raise SystemExit("python -s -B -X utf8 test_edge.py --run")
    test()
