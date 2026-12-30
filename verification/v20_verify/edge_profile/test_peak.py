"""Small synthetic checks only. No E97 reader, capture files, or images on disk."""
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/'seat_rigid'))
import small_job
if __name__ == '__main__':
    small_job.start()
sys.path[:0] = [str(HERE), str(HERE.parent/'geometry'), str(HERE.parents[2]/'software/host_pc')]

import numpy as np
import curve_peak as cp
import geometry_trial as trial


def trace(center=80., shift=0., fold=2, extra=None):
    mm = np.linspace(72., 88., 129)
    response = np.empty((4, len(mm), 4))
    for k in range(4):
        spot = center+(shift if k == fold else 0.)
        y = 18.*np.exp(-.5*((mm-spot)/.48)**2)
        if extra is not None and k == 0:
            y += 20.*np.exp(-.5*((mm-extra)/.48)**2)
        response[k] = y[:, None]
    return cp.Curve(mm, 1., response)


def visit(angle, depth):
    c, s = np.cos(np.deg2rad(angle)), np.sin(np.deg2rad(angle))
    axes = np.array([[0., -1., 0.], [c, 0., -s], [s, 0., c]])
    camera = dict(cx=159., cy=120., d_cx=-1.25, fx=390., fy=396., baseline_mm=30.)
    return SimpleNamespace(chart=SimpleNamespace(cam=camera), init=np.array([110., 144., 88.]),
                           origin=np.array([0., 55., depth]), axes=axes, query=False)


def render(view, axis, truth):
    """Generate a continuous blurred line independently of the profile sampler."""
    cam = view.chart.cam
    up, right, inward = view.axes
    if axis == 'depth':
        p = view.origin+np.sign(inward[0])*72.*right+truth*inward
        ends = np.array([p, p+110.*up])
    else:
        p = view.origin+truth*up
        ends = np.array([p-72.*right, p+72.*right])
    y, x = np.indices((240, 320), dtype='f')
    images = []
    for eye in (0, 1):
        u = cam['cx']-eye*cam['d_cx']+cam['fx']*(ends[:, 0]-eye*cam['baseline_mm'])/ends[:, 2]
        v = cam['cy']+cam['fy']*ends[:, 1]/ends[:, 2]
        du, dv = u[1]-u[0], v[1]-v[0]
        r = ((x-u[0])*dv-(y-v[0])*du)/np.hypot(du, dv)
        images.append((120.+75.*np.tanh(r/.8)).astype('f'))
    return (*images, *(im.copy() for im in images))


class Profiles(unittest.TestCase):
    def test_physical_coordinates_both_rear_sides(self):
        for name, hidden in (('depth', 90.), ('height', 108.)):
            views = [visit(34., 610.), visit(-42., 725.)]
            items = [cp.observe(v, render(v, name, hidden), name) for v in views]
            audit = {}
            answer = cp.common(items, audit)
            self.assertLess(abs(answer-hidden)*max(i.rate for i in items), .8)
            self.assertEqual((audit['folds'], audit['omitted']), (3, 2))

    def test_competing_local_peaks_retained(self):
        items = [trace(extra=x) for x in (75., 83., 85.5)]
        self.assertTrue(all(abs(i.mm[np.argmax(i.response[0, :, 0])]-80.) > 2. for i in items))
        audit = {}
        self.assertAlmostEqual(cp.common(items, audit), 80.)
        self.assertEqual(audit['omitted'], 3)

    def test_duplicate_or_single(self):
        a = trace()
        for batch in ([a], [a, a]):
            with self.assertRaisesRegex(ValueError, 'duplicate_or_single'):
                cp.common(batch, {})

    def test_moving_fold_and_reverse_contrast(self):
        for fold in (1, 2, 3):
            with self.assertRaisesRegex(ValueError, 'changed_peak'):
                cp.common([trace(shift=2., fold=fold), trace(shift=2., fold=fold)], {})
        a = trace()
        a.response[1] *= -1.
        with self.assertRaisesRegex(ValueError, 'changed_polarity'):
            cp.common([a, trace()], {})

    def test_no_texture_or_localized_mark(self):
        for n in (0, 2):
            a = trace()
            a.response[:, :, n:] = 0.
            with self.assertRaisesRegex(ValueError, 'low_contrast'):
                cp.common([a, trace()], {})

    def test_indistinguishable_and_clipped(self):
        a, b = trace(), trace()
        for t in (a, b):
            t.response[:] += trace(84.).response
        with self.assertRaisesRegex(ValueError, 'competing_peak'):
            cp.common([a, b], {})
        with self.assertRaisesRegex(ValueError, 'window_boundary'):
            cp.common([trace(72.), trace(72.)], {})

    def test_leave_one_out_rejects_only_jointly_supported(self):
        # The pair has a convincing common peak, but removing one leaves a
        # rival at a different physical span. No averaging the challenges.
        audit = {}
        with self.assertRaisesRegex(ValueError, 'omitted_peak_mismatch|weak_support'):
            cp.common([trace(extra=75.), trace(extra=85.)], audit)
        self.assertEqual(audit['stage'], 'leave_one_aux')

    def test_no_side_no_hidden_information(self):
        v = visit(0., 700.)
        with self.assertRaisesRegex(ValueError, 'missing_side'):
            cp.observe(v, render(v, 'height', 108.), 'depth')
        v.query = True
        with self.assertRaisesRegex(ValueError, 'not_an_auxiliary'):
            cp.observe(v, render(v, 'height', 108.), 'height')

    def test_registration_and_single_axis_failure(self):
        views = [visit(30., 650.), visit(-38., 720.)]
        from geometry_v11.v20.partial_fit import COEFF
        initial = [v.origin+(COEFF*v.init)@v.axes for v in views]
        peaks = dict(height=108., depth=90.)
        _, _, updates = trial._placement(initial, peaks)
        for v, p in zip(views, updates, strict=True):
            self.assertLess(trial._alignment(v, p, peaks), 1.e-8)
            with self.assertRaisesRegex(ValueError, 'registered_line_shift'):
                trial._alignment(v, p+[6., 0., 0.], peaks)
        audit = {}
        cache = {id(v): dict(depth=trace(), height='no_upper_rim') for v in views}
        with self.assertRaisesRegex(ValueError, 'unconfirmed_profile'):
            trial._peaks([None, *views], cache, audit)
        self.assertEqual((audit['depth']['reason'], audit['height']['reason']),
                         ('ok', 'no_upper_rim'))

    def test_half_means_and_detachment(self):
        a = [dict(left=np.full((3, 4), k, 'u1'), right=np.full((3, 4), 20+k, 'u1'))
             for k in range(8)]
        avg = cp.halves(a)
        a[0]['left'].fill(100)
        self.assertEqual([float(im[0, 0]) for im in avg], [1.5, 21.5, 5.5, 25.5])


if __name__ == '__main__':
    suite = unittest.main(exit=False, verbosity=2)
    print('peak MiB', small_job.room())
    if not suite.result.wasSuccessful():
        raise SystemExit(1)
