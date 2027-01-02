"""End-to-end optical corrections of noisy silhouette nominations."""
from time import perf_counter

import profile_trial as prior
from trial import measure
from geometry_v11.v21 import gravity_profile, contour
from geometry_v11.panels import need


def detector(frames, cam):
    t = perf_counter()
    trace = {}
    try:
        chart, meta, ev = prior.observation(frames, cam)
        trace['floor'] = (perf_counter()-t)*1000.
        trace['scatter_px'] = meta['sigma_px']
        t = perf_counter()
        proposal = gravity_profile.propose(cam, chart.n, chart.h, meta['sigma_px'], *ev.observed)
        trace['profile'] = (perf_counter()-t)*1000.
        trace.update(proposal.score)
        need(trace['min_span_px'] >= 5. and trace['q_p75'] < 10., 'unusable_initial')
        t = perf_counter()
        _, pose, stats = contour.estimate(proposal.box, cam, chart.n, chart.h,
                                          meta['sigma_px'], ev.eyes, *ev.observed)
        trace['fit'] = (perf_counter()-t)*1000.
        trace.update(stats)
        model = contour.inspect(pose, cam, stats).model(cam)
        return model, 'contour_proposal', trace
    except measure.NUMERIC as e:
        return None, str(e)[:75] or 'refused', trace


if __name__ == '__main__':
    prior.run(detector)
