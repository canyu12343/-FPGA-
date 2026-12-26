"""Predict synthetic sensors only. No ground truth, pose or scene names enter fit."""
from argparse import ArgumentParser
from functools import partial
from hashlib import sha256
from pathlib import Path
from unittest.mock import patch

import dev_roll as d
from precision_benchmark import DIRECT, acquire, native, predict, source
import precision_scenes as scenes


class Enlarged(scenes.Scene):
    """Control for the angular size of distant objects. Keep the noise seeds."""
    @property
    def dims(self):
        return tuple(1.5*v for v in super().dims)


def matrix(large=False):
    if large:
        for scene in scenes.matrix():
            if scene.distance >= 2000:
                yield Enlarged(**vars(scene))
    else:
        yield from scenes.matrix()


def sensors(large):
    if not large:
        yield from scenes.sensors()
    else:
        for scene in matrix(True):
            yield tuple(scenes.frames(scene)), dict(scenes.CAM)


def identity(compact=False):
    if compact:
        # The cold path imports the optional solver lazily. Pin it *before*
        # the first observation so even an unsuccessful trial remains sealed.
        from geometry_v11.v19 import discover_compact
        d.require(discover_compact.__file__, "missing optional solver")
    record = source()
    for name in (__file__, scenes.__file__):
        file = Path(name).resolve()
        record[file.relative_to(d.ROOT).as_posix()] = sha256(file.read_bytes()).hexdigest()
    return record


def main(large, compact):
    frozen = identity(compact)
    d.require(native.connect(), "build verified geometry acceleration first")
    rows = {}
    # Reuse exactly the same seed, installation and precision gates as E97.
    # Only the proposal source may change when the ordinary cold path fails.
    cold = partial(acquire.cold, compact=True) if compact else acquire.cold
    with patch.object(acquire, "cold", cold):
        for frames, camera in sensors(large):
            digest = d.digest(frames)
            d.require(digest not in rows, "duplicate synthetic burst")
            rows[digest] = predict(frames, camera)
            d.require(d.digest(frames) == digest, "changed input")
            if len(rows) % 9 == 0:
                print("predictions", len(rows), flush=True)
    d.require(len(rows) == (18 if large else 36) and frozen == identity(compact),
              "incomplete or mixed sources")
    d.save("precision_sim", dict(type="analytic_predictions", source=frozen, rows=rows,
           methods=DIRECT, board=False, blind=False, simulated_q6=True,
           large=large, compact=compact, accuracy_verified=False))


if __name__ == "__main__":
    parser = ArgumentParser()
    parser.add_argument("--large", action="store_true", help="matched 1.5x bodies at 2 m and 3 m")
    parser.add_argument("--compact", action="store_true", help="extra measured-floor proposal")
    args = parser.parse_args()
    main(args.large, args.compact)
