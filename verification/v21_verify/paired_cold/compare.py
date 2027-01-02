"""Bounded Win64 E97 replay. One acquisition owner. One anonymous lid slot."""
import os
import shutil
import sys
from pathlib import Path
from time import perf_counter

HERE = Path(__file__).resolve().parent


def reserve():
    if not sys.dont_write_bytecode or not sys.flags.utf8_mode or sys.flags.no_user_site:
        raise SystemExit("use -B -X utf8")
    import psutil
    sys.path.insert(0, str(HERE.parents[1]/'v20_verify/seat_rigid'))
    from small_job import budget, room
    p = psutil.Process()
    ids = p.cpu_affinity()[-2:]
    if (len(ids) != 2 or psutil.virtual_memory().available < 2150*budget.MIB
            or min(shutil.disk_usage(x).free for x in (Path.cwd(), 'C:/')) < 20*1024**3):
        raise SystemExit('postpone_low_headroom')
    budget.LIMIT = 350*budget.MIB
    budget.reserve()
    p.cpu_affinity(ids)
    import ctypes as ct
    stats = (ct.c_uint64*13)()
    if (not budget.kernel.K32GetPerformanceInfo(stats, ct.sizeof(stats))
            or (stats[2]-stats[1])*stats[10] < 7*1024**3+budget.LIMIT):
        raise SystemExit('postpone_low_commit')
    for name in ('NUMBA_NUM_THREADS', 'OPENCV_FOR_THREADS_NUM'):
        os.environ[name] = '1'
    import cv2
    cv2.setNumThreads(1)
    cv2.ocl.setUseOpenCL(False)
    cv2.setRNGSeed(1703)
    room()


def run():
    reserve()
    sys.path.insert(0, str(HERE.parent/'support_fit'))
    from predict import d, lab, room, need, measure, ungraded, tr, np
    from geometry_v11.v19 import acquire
    from geometry_v11.v21 import paired_cold
    from geometry_v11.v20.reentry import stationary

    def once(engine, frames):
        trace = {}
        t = perf_counter()
        try:
            if engine is None:
                initial = acquire.cold(frames, dict(cam), trace=trace, uprights=False,
                                       temporal_guard=True, facet_slot=[])
            else:
                initial = engine.cold(frames, dict(cam), trace=trace)
            checked = acquire.reviewed(initial, frames, 'refine')
            result = tr.shape(checked.proposal, cam)
        except measure.NUMERIC as exc:
            result = {'reason': str(exc)[:90] or 'refused'}
        elapsed = 1000.*(perf_counter()-t)
        need(trace.get('floor_observed') and 'sides' in trace and 'lid' in trace,
             'incomplete_path')
        observable = ('motion', 'motion_backend', 'floor', 'source', 'lid', 'sides',
                      'half_check', 'review', 'review_half_check')
        pair = trace.get('joint_ms', trace['lid_ms']+trace['sides_ms'])
        return (result, {k:trace.get(k) for k in observable}), (pair, elapsed)

    need(np.__version__ == '2.0.2' and ungraded() and lab.native.connect(),
         'estimator_environment')
    records, cam = lab.reference()
    pairs, seen = [], set()
    t = perf_counter()
    with paired_cold.Session() as session:
        print('ready ms', round(1000.*(perf_counter()-t), 3), room(), flush=True)
        for uid, frames in lab.exposures(records, cam, budget_check=room):
            room()
            need(stationary.measure_scope(frames) <= 1., 'not_stationary')
            order = (0, 1) if len(seen) % 2 == 0 else (1, 0)
            compared = {k:once((None, session)[k], frames) for k in order}
            need(compared[0][0] == compared[1][0], 'different_outcome')
            need(compared[0][0][0] == records[uid], 'historical_mismatch')
            need(not any(memoryview(session._buf).cast('B')), 'unwiped_slot')
            pairs.append([compared[k][1] for k in (0, 1)])
            need(uid == d.digest(frames) and uid not in seen and ungraded(), 'bad_window')
            seen.add(uid)
            if len(seen) % 9 == 0:
                print('paired', len(seen), room(), flush=True)
            del frames, compared
    need(seen == set(records) and len(seen) == 27 and ungraded()
         and lab.reference() == (records, cam), 'cohort_mismatch')
    print('matched models/refused', sum('dims' in x for x in records.values()),
          sum('reason' in x for x in records.values()), room())
    values = np.asarray(pairs)
    for axis, name in enumerate(('nominate', 'total')):
        a, b = values[:, :, axis].T
        print(name, 'old/new ms P50 P90', np.percentile([a, b], [50, 90], axis=1).T.round(3).tolist(),
              'faster', int((b < a).sum()), 'paired median', round(float(np.median(a-b)), 3),
              'by order', [round(float(np.median((a-b)[k::2])), 3) for k in (0, 1)])


if __name__ == '__main__':
    run()
