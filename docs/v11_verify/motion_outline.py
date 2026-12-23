"""Compare a stereo outline with two eight-exposure baselines on Handle1.

Read the existing compiled E95 synthetic RTL development stream. Access
neither the scene generator nor any dimension label in the prediction pass.
"""
import time
from pathlib import Path
from motion_course import OUT, course
from dev_pixels import require, sha, stamp, store, cv2
from geometry_v11 import field_solve, measure
from geometry_v11.optics import native
from geometry_v11.joint import outline_floor


def inputs():
    paths = [Path(__file__), Path(__file__).with_name("motion_course.py")]
    paths += [Path(x.__file__) for x in (outline_floor, field_solve, native, outline_floor.background,
                                         outline_floor.support, measure)]
    return {p.name:sha(p) for p in paths}


def compute(frames, cam, refs):
    start = time.perf_counter()
    try:
        row = outline_floor.experiment(frames, cam, refs)
    except measure.NUMERIC as ex:
        row = dict(reason=str(ex)[:80])
    return dict(row, ms=1000.*(time.perf_counter()-start))


def run():
    cv2.setNumThreads(1)
    require(native.connect(), "same native grid required")
    src = inputs()
    rows = []
    for k, (receipt, frames, cam) in enumerate(course()):
        try:
            refs = (field_solve.Background(frames[:8], cam),)
        except measure.NUMERIC:
            refs = ()
        shots = []
        for j in (8, 32):
            item = compute(frames[j:j+8], cam, refs)
            shots.append(dict(item, end=j+7))
            print(k, j, item.get("reason", ""), item.get("width", "-"),
                  item.get("coarse", {}).get("reason", "ok"), item.get("refined", {}).get("reason", "ok"),
                  round(item["ms"],1), flush=True)
        rows.append(dict(receipt=receipt,cam=cam,trials=shots))
    dest = OUT/("contour_course_"+stamp()+".json")
    require(dest.resolve()==dest and not dest.exists() and len(rows)==28 and src==inputs(), "output")
    store(dest, dict(inputs=src, synthetic=True, development_only=True, epoch=95, observations=rows))
    print(dest.name, sha(dest))


if __name__ == "__main__":
    run()
