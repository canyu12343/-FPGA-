"""Use the three public HD development suites. No labels or pose metadata."""
from collections import Counter
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from constrained import predict as dev
from planar_boundary import split
from geometry_v11.v20 import review_once, still_fast, wire
import cv2
import numpy as np


def compare():
    cv2.setNumThreads(1)
    counts = Counter()
    for suite in dev.SUITES:
        marks, visits = [], []
        camera = None
        for n, frames, cam, tag in dev.inputs(suite):
            if camera is None:
                camera = cam
            dev.require(cam == camera and n == len(marks) and tag not in marks, "changed_slot")
            marks.append(tag)
            base = still_fast.prepare(frames[:8], cam)
            alt, info = split.prepare(frames[:8], cam)
            dev.require(alt.signatures == base.signatures, "changed_initial_exposures")
            if base.ordinary:
                dev.require(not info["fallback"] and alt.ordinary and
                            np.array_equal(base.initial["corners"], alt.initial["corners"]),
                            "changed_valid_initial")
            visits.append((base.reason, alt.reason, info["fallback"],
                           alt.initial if alt.ordinary else None))
            del frames, base, alt
        dev.require(len(marks) == (4 if suite == "shift_walk" else 12), "wrong_counts")
        scored = 0
        for n, frames, cam, tag in dev.inputs(suite):
            dev.require(cam == camera and n == scored and marks[n] == tag, "changed_check")
            old, new, fallback, seed = visits[n]
            held = [dict(disp_q=k["disp_q"].copy(), conf=k["conf"] & wire.CONF_LIVE)
                    for k in frames[8:]]
            del frames
            group = "empty" if n % 4 == 3 else "nonempty"
            counts[group] += 1
            counts[group+"_fallback"] += int(fallback)
            counts[group+"_original"] += int(old == "ok")
            counts[group+"_candidate"] += int(new == "ok")
            answer = review_once.one(seed, camera, review_once.planes(held))
            counts[group+"_verified"] += int(answer["strict"])
            counts[group+"_new_verified"] += int(fallback and answer["strict"])
            scored += 1
            print(suite, n, old, new, answer["reason"], flush=True)
        dev.require(scored == len(marks), "missing_second_pass")
    return dict(counts=counts, peak_mib=dev.peak(), diagnostic=True, publish=False)


if __name__ == "__main__":
    print(json.dumps(compare(), allow_nan=False, sort_keys=True))
