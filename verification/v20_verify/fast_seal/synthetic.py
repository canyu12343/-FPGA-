"""Small, deterministic cuboids. Nothing is loaded from a sample library."""
import os
from pathlib import Path
import sys

VERIFY = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(VERIFY / "real_rim"), str(VERIFY.parents[1] / "software/host_pc")]
for name in ("OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "OMP_NUM_THREADS",
             "OPENCV_FOR_THREADS_NUM", "NUMEXPR_NUM_THREADS"):
    os.environ[name] = "1"

guard = None
_entry = Path(sys.argv[0]).resolve()
if os.name == "nt" and _entry in (Path(__file__).with_name("test_rows.py").resolve(),
                                    Path(__file__).with_name("test_review.py").resolve()):
    import memory_guard as guard
    guard.LIMIT = 149*guard.MiB
    guard.restrict()


def room():
    if guard is not None:
        guard.free()
        values = (guard.C.c_ulonglong * 13)()
        if not guard.kernel.K32GetPerformanceInfo(values, guard.C.sizeof(values)):
            raise guard.C.WinError(guard.C.get_last_error())
        if values[5]*values[10] <= 2.5*1024**3:
            raise SystemExit("postpone_low_ram")
        return guard.peak()


room()
import cv2
import numpy as np
cv2.setNumThreads(1)

CAM = dict(width=1280, height=720, fx=1147., fy=1146., cx=635., cy=369.,
           baseline_mm=30.46, d_cx=.12)


def model(yaw=.55, pitch=.12, roll=.035, center=(35., 24., 1860.),
          sides=(228., 364., 194.)):
    a, b = np.cos(yaw), np.sin(yaw)
    axes = np.array([[0., -1., 0.], [-a, 0., b], [b, 0., a]])
    turn = cv2.Rodrigues(np.array([pitch, 0., roll]))[0]
    corners = ((np.arange(8)[:, None] & [1, 2, 4]) > 0) - .5
    xyz = center + (corners*sides) @ axes @ turn.T
    return dict(corners=xyz.tolist(), method="walls")
