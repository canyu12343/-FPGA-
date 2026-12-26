"""Stop old output on live motion, loss of input and late worker results."""
from dataclasses import replace
import threading

from test_auto_v19 import (Receiver, Scene, SimpleNamespace, acquire, cv2, Future,
                           patch, require, sample, session, time, verify)
from geometry_v11.studio.stream import Stream


def drive(scene, raw, solved, rate, speed):
    """Observe motion at an independent sequence of pinhole positions."""
    driver = Receiver(scene.cam, rate)
    ctrl = session.Automatic(driver.geom, refinement="refine")
    done = Future()
    done.set_result(solved)
    try:
        with patch.object(ctrl.pool, "submit", return_value=done):
            for k in range(25):
                pixels = raw[k] if k < 12 else sample(scene.render((k-11)*speed), k)
                args = driver.emit(pixels, k)
                answer = ctrl.update(*args)
                if k == 11:
                    verify(answer, args, ("live",))
                    proof = answer["box"]["evidence"]
                    require(proof["anchor_method"] == answer["box"]["method"] and
                            "anchor_roof" not in proof and "temporal_faces" not in proof,
                            "an unreviewed observation was labelled as reviewed")
                elif k >= 12:
                    verify(answer, args, ("checking", "lost", "waiting", "discovering"))
        log = ctrl.report()
        withdrawal = log["stages_ms"]["withdraw_decision"]["max"]
        require(log["counts"]["withdrawn"] == 1 and withdrawal < 250., "late motion veto")
        print("movement", rate, speed, "px/exposure, first veto ms", round(withdrawal, 3))
    finally:
        ctrl.close()


def no_next_packet():
    """Use the actual presentation endpoint; no sockets and no real wall wait."""
    f = dict(seconds=1., raw=b"test")
    tracker = SimpleNamespace(ready=threading.Condition(),
        output=(7, f, dict(key="sample", live=True)),
        rx=SimpleNamespace(closed=False, read=lambda _: (7, [f], 0, {})), fault="")
    with patch("geometry_v11.studio.stream.time.perf_counter", return_value=1.249):
        meta, data = Stream.head(tracker, timeout=.001)
        require(meta["live"] and data == f["raw"], "expiry test missing positive control")
    for stamp in (1.25, 1.251, 34.):
        with patch("geometry_v11.studio.stream.time.perf_counter", return_value=stamp):
            meta, data = Stream.head(tracker, timeout=.001)
            require(not meta["live"] and data is None, "stale model on disconnected stream")


def delayed_worker(scene, raw, solved):
    driver = Receiver(scene.cam, 42)
    ctrl = session.Automatic(driver.geom, refinement="refine")
    done = Future()
    done.set_result(solved)
    try:
        with patch.object(ctrl.pool, "submit", return_value=done):
            for k in range(8):
                ctrl.update(*driver.emit(raw[k], k))
        ctrl.pending = replace(ctrl.pending, submitted=time.perf_counter()-2.25)
        args = driver.emit(raw[8], 8)
        # A new job is permitted. The delayed candidate may never be promoted.
        with patch.object(ctrl.pool, "submit", return_value=Future()):
            verify(ctrl.update(*args), args, ("waiting", "discovering"))
        require(ctrl.live is None and ctrl.report()["reasons"]["expired_worker"] == 1,
                "late worker was allowed to nominate")
    finally:
        ctrl.close()


def corrupted_window(scene, raw):
    """The latest packet is good but an earlier certificate is incomplete."""
    driver = Receiver(scene.cam, 42)
    ctrl = session.Automatic(driver.geom)
    try:
        for k in range(8):
            args = driver.emit(raw[k], k)
            if k == 7:
                del driver.ring[0]["certificate"]["loc_ok"]
            ctrl.update(*args)
        require(ctrl.job is not None, "header test did not enter asynchronous verifier")
        candidate, reason, _ = ctrl.job.result(timeout=4.)
        require(candidate is None and reason == "invalid_initial_header", "worker header error")
        args = driver.emit(raw[8], 8)
        verify(ctrl.update(*args), args, ("waiting", "discovering"))
        require(ctrl.live is None and ctrl.report()["counts"]["rejected_invalid_initial_header"] == 1,
                "corrupt earlier frame escaped")
    finally:
        ctrl.close()


def run():
    cv2.setNumThreads(1)
    no_next_packet()
    scene = Scene()
    base = scene.render()
    raw = [sample(base, k) for k in range(12)]
    for hz in (42, 30):
        receiver = Receiver(scene.cam, hz)
        for k in range(8):
            receiver.emit(raw[k], k)
        solved = acquire.initialize(receiver.geom, tuple(receiver.ring), refinement="refine")
        require(solved[0] is not None, solved[1])
        for speed in (.15, .25, .50):
            drive(scene, raw, solved, hz, speed)
        if hz == 42:
            delayed_worker(scene, raw, solved)
            corrupted_window(scene, raw)
    print("PASS sustained movement, expired job and expired stream")


if __name__ == "__main__":
    run()
