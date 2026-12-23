"""An opt-in scheduling experiment scoped strictly to the UDP child we start.

No global Windows policy, device, affinity or persistent priority changes.
The reader process exits with its owning session.
"""
from contextlib import contextmanager
import multiprocessing as mp
import os


@contextmanager
def preferred(open_stream):
    import psutil
    if os.name!="nt":raise RuntimeError("requires a Windows receiver")
    previous={item.pid for item in mp.active_children()}
    with open_stream as rx:
        launched=[p for p in mp.active_children() if p.pid not in previous]
        if len(launched)!=1 or not launched[0].daemon:
            raise RuntimeError("could not identify a unique new child")
        worker=launched[0]
        proc=psutil.Process(worker.pid)
        if (not worker.is_alive() or proc.ppid()!=os.getpid() or
                proc.nice()!=psutil.NORMAL_PRIORITY_CLASS):
            raise RuntimeError("unexpected receiver state")
        proc.nice(psutil.ABOVE_NORMAL_PRIORITY_CLASS)
        try:
            if proc.nice()!=psutil.ABOVE_NORMAL_PRIORITY_CLASS:
                raise RuntimeError("priority change failed")
            yield rx
        finally:
            if worker.is_alive() and proc.is_running() and proc.ppid()==os.getpid():
                try:proc.nice(psutil.NORMAL_PRIORITY_CLASS)
                except psutil.NoSuchProcess:pass
