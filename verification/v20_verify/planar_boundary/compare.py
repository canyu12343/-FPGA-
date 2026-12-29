"""Post-hoc signed development example. No replay, permission or scoring."""
import json
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from planar_check import window
from planar_boundary.split import prepare
from geometry_v11.v20 import review_once, still_fast


def audit():
    first, held, camera, _ = window.load()
    original = still_fast.prepare(first, camera)
    candidate, tracking = prepare(first, camera)
    # No measurements on the reserved frames until both results are fixed.
    rows = {}
    for name, item in (("original", original), ("binocular", candidate)):
        model = item.initial if item.ordinary else None
        rows[name] = dict(initial=item.reason, constraints=len(item.constraints),
                          check=review_once.one(model, camera, review_once.planes(held)))
    return dict(input="view132", development=True, publish=False,
                detector=tracking, comparison=rows)


if __name__ == "__main__":
    print(json.dumps(audit(), allow_nan=False, sort_keys=True))
