"""Separate study with the same six E97 references as the published joint baseline.

The earlier session may supply an empty reference to the later one only
if the same stereo registration passes. Never compare an empty to itself.
"""
from pathlib import Path
from dev_pixels import require, sha, stamp, store, cv2
from field_predict import data_hash
from joint_predict import roster
from motion_outline import inputs, compute, OUT, native


def run():
    cv2.setNumThreads(1)
    require(native.connect(), "native")
    src = inputs()
    samples = {}
    for key, frames, cam, refs in roster():
        tag = key[:7]
        digest = data_hash(frames)
        row = compute(frames,cam,refs)
        require(tag not in samples and data_hash(frames)==digest,"invalid roster")
        samples[tag] = dict(digest=digest, cam=cam, trial=row, references=len(refs))
        print(len(samples), len(refs), row.get("reason", "-"),
              row.get("coarse", {}).get("reason", "-"), row.get("refined", {}).get("reason", "-"), flush=True)
    dest = OUT/("contour_field_"+stamp()+".json")
    require(dest.resolve()==dest and not dest.exists() and len(samples)==27 and src==inputs(), "coverage")
    store(dest,dict(epoch=97, development_only=True, blind_opened=False, accuracy_verified=False,
                    driver=sha(Path(__file__)), roster=sha(Path(__file__).with_name("joint_predict.py")),
                    inputs=src, observations=samples))
    print(dest.name, sha(dest))


if __name__=="__main__":
    run()
