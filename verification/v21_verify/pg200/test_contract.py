"""Boundary checks for the synthetic development stand, with no calibration files."""
from unittest import TestCase, main, mock

import trial
from trial import np
import camera
from scanline import match


class Contract(TestCase):
    def test_strict_thresholds(self):
        target = dict(dims=(200., 100., 50.), rig_range_mm=1000.)
        for t in camera.LEVELS.values():
            good = dict(dims=target['dims'], rig_range_mm=1000., volume_cm3=1000.)
            self.assertTrue(trial.grade(good, target, t)['five'])
            for field in ('rig_range_mm', 'volume_cm3'):
                on_limit = dict(good, **{field: 1000.+10.*t})
                self.assertFalse(trial.grade(on_limit, target, t)['five'])
            side = dict(good, dims=(200.-2*t, 100., 50.))
            self.assertFalse(trial.grade(side, target, t)['sides'])
        with self.assertRaises(ValueError):
            trial.grade(dict(good, volume_cm3=float('nan')), target, 1.)
        self.assertIsNone(trial.grade(None, target, 1.)['errors'])

    def test_gate_denominator(self):
        rows = [dict(width=640, mode='ideal', baseline=30.185, clipped=i == 2,
                     occluded=i == 3, model=i in (0, 3), sides=i == 0,
                     volume=i == 0, five=i == 0, errors=[0.]*5, solve_ms=0.,
                     reason='refused') for i in range(4)]
        with mock.patch.object(trial, 'budget', return_value=0):
            r = trial.summary(rows)
        self.assertEqual([r[k] for k in ('full_view', 'detected', 'five',
                                        'adverse', 'adverse_models')], [2, 1, 1, 2, 1])
        self.assertFalse(r['verified_hardware'])

    def test_only_eyes_to_matcher(self):
        pair = tuple(np.full((12, 26), val, np.uint8) for val in (33, 11))
        q = np.full(pair[0].shape, 712, np.uint16)
        conf = np.full_like(pair[0], 195)
        with mock.patch('scanline.match', return_value={'ref_q': q, 'ref_conf': conf}) as call:
            q1, c1 = camera.stereo(pair)
            call.assert_called_once_with(*pair, dmax=96)
            self.assertIs(q, q1)
            self.assertIs(conf, c1)

    def test_q6_d96_and_occlusion(self):
        eye = np.full((20, 192), 100, 'u1')
        d = np.full(eye.shape, 7., 'f8')
        d[:, 110] = 96.
        hidden = np.zeros(eye.shape, bool)
        hidden[:, 120] = True
        q, c = camera.analytical(eye, d, hidden, camera.cases()[0], 'ideal', 0)
        for i in (0, 6, 110, 120):
            self.assertTrue(np.all((q[:, i] == 65535) & (c[:, i] == 0)))
        self.assertTrue(np.all((q[:, 70] == 448) & (c[:, 70] == 0xef)))

    def test_memory_before_copy(self):
        x = np.broadcast_to(np.uint8(0), (4096, 4096))
        with self.assertRaisesRegex(ValueError, 'memory budget'):
            match(x, x)

    def test_no_analytical_offsets_in_stereo(self):
        from dataclasses import replace
        with self.assertRaisesRegex(ValueError, 'bias_not_a_camera_effect'):
            camera.burst(replace(camera.cases()[0], bias=.15), 640, 'stereo')


if __name__ == '__main__':
    main()
