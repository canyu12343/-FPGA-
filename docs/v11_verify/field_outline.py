"""Unlabelled, development-only optical experiment at the two E97 sites."""
from pathlib import Path
from dev_pixels import require, sha, stamp, store, cv2
from field_predict import data_hash
from studio_archive import EARLY, SESSION, session, bursts
from motion_outline import inputs, compute, OUT, native, field_solve, measure


def run():
    cv2.setNumThreads(1)
    require(native.connect(), "native")
    src = inputs()
    samples = {}
    for name in (EARLY, SESSION):
        # Use the same source selection in both experiments, and never
        # choose a reference by the dimensions it would produce.
        references = {}
        ground = list(bursts(session(name), "empty_ref"))
        for key, frames, cam in ground:
            try:
                references[key] = field_solve.Background(frames, cam)
            except measure.NUMERIC as ex:
                print("reference unavailable", str(ex)[:60], flush=True)
        print("reference count", len(references), flush=True)
        for batch in (ground, bursts(session(name), "dev_tune")):
            for key, frames, cam in batch:
                tag = key[:7]
                need_refs = [v for k,v in references.items() if k!=key]
                digest = data_hash(frames)
                row = compute(frames, cam, need_refs)
                require(tag not in samples and digest == data_hash(frames), "capture")
                samples[tag] = dict(digest=digest, cam=cam, trial=row)
                print(len(samples), row.get("reason", "-"), row.get("width", "-"),
                      row.get("coarse", {}).get("reason", "-"), row.get("refined", {}).get("reason", "-"),
                      flush=True)
    dest = OUT/("contour_field_"+stamp()+".json")
    require(dest.resolve()==dest and not dest.exists() and len(samples)==27 and src==inputs(), "coverage")
    store(dest,dict(epoch=97, development_only=True, blind_opened=False, accuracy_verified=False,
                    driver=sha(Path(__file__)), inputs=src, observations=samples))
    print(dest.name, sha(dest))


if __name__=="__main__":
    run()
