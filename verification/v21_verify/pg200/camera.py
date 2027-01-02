"""Synthetic short-baseline camera for the existing geometry interfaces.

No file input. Only the renderer may see ideal disparity and occlusion planes.
The solver receives eight independent eye pairs, intrinsics and Q6 fields.
"""
from dataclasses import dataclass, replace
from pathlib import Path
import os
import sys

for _var in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS',
             'NUMEXPR_NUM_THREADS', 'OPENCV_FOR_THREADS_NUM'):
    os.environ[_var] = '1'

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parents[2]/'software/host_pc'), str(HERE.parent)]
from udp_contest_v9 import DTYPE, reliable
from virtual_rig import scene, Q6NoiseConfig
from virtual_rig.disparity import simulate_q6

cv2.setNumThreads(1)

# Nominal design points for sensitivity analysis. Never deploy as calibration.
FOCAL = {640: 613.25, 1280: 1060.}
B_SHORT = 30.185
B_LONG = 85.
CAP = 96 * 64
LEVELS = {500: 1., 1000: 1.5, 2000: 2., 3000: 3.}


@dataclass(frozen=True)
class Case:
    seed: int
    distance: int
    dims: tuple
    yaw: float
    pitch: float
    material: str = 'print'
    bias: float = 0.
    occluded: bool = False
    offset: tuple = (0., 0.)

    def rotate(self, turn):
        return replace(self, yaw=self.yaw + turn)


def cases():
    # Keep failures, including deliberate adverse examples. Use the same
    # physical object/texture per row in both modes and at both resolutions.
    return (
        Case(21, 1000, (270., 138., 180.), 34., 23.),
        Case(28, 500, (174., 72., 105.), 27., 28.),
        Case(30, 500, (174., 72., 105.), -32., 28., 'white'),
        Case(41, 1000, (280., 92., 160.), -14., 21.),
        Case(72, 2000, (370., 200., 240.), 28., 14.),
        Case(91, 2000, (288., 90., 155.), -43., 14., 'white'),
        Case(108, 3000, (425., 220., 320.), 35., 11.),
        Case(109, 3000, (425., 220., 320.), -35., 11.),
        Case(133, 1000, (245., 45., 116.), 6., 18.),
        Case(162, 1000, (310., 170., 188.), 45., 18., occluded=True),
        Case(163, 500, (320., 130., 195.), 32., 26., offset=(16., 0.)),
    )


def optics(case, width, base):
    """Return the nominal camera and rendered rays. No resampling of a VGA frame."""
    if width not in FOCAL or base not in (B_SHORT, B_LONG):
        raise ValueError('unregistered_simulation')
    f = FOCAL[width]
    return scene(case.seed, width=width, distance_mm=case.distance, yaw_deg=case.yaw,
                 dims_mm=case.dims, material=case.material, pitch_deg=case.pitch,
                 aim_offset_deg=case.offset, occlusion=case.occluded,
                 baseline_mm=base, fx=f, fy=f, d_cx=0., q6_noise=False,
                 sensor_noise_std=0., plane_angle_noise_deg=0., plane_h_noise_mm=0.,
                 aa_samples=2)


def eye_pair(eyes, seed, time):
    if not 0 <= time < 8:
        raise ValueError('invalid_exposure')
    rng = np.random.default_rng([seed, time, 31337])
    pair = []
    for im in eyes:
        image = im.astype(np.float32)
        image += rng.standard_normal(im.shape, dtype=np.float32) * 1.25
        pair.append(np.clip(np.rint(image), 0., 255.).astype('u1'))
    return tuple(pair)


def package(pair, codes, conf):
    """Build a synthetic burst component, never a network or authenticity token."""
    l, r = pair
    if (l.shape not in ((480, 640), (720, 1280)) or
            any(a.shape != l.shape for a in (r, codes, conf)) or
            any(a.dtype != np.uint8 for a in (l, r, conf)) or codes.dtype != np.uint16):
        raise ValueError('invalid_exposure')
    f = np.empty(l.shape, DTYPE)
    f['raw_left'] = f['left'] = l
    f['raw_right'] = f['right'] = r
    f['disp_q'], f['conf'] = codes, conf
    f.setflags(write=False)
    return f


def stereo(pair):
    """Independent of masks, analytical disparity, plane and reference size."""
    from scanline import match
    result = match(*pair, dmax=96)
    return result['ref_q'], result['ref_conf']


def analytical(eye, disp, hidden, case, mode, i):
    if mode == 'ideal':
        cfg = Q6NoiseConfig.zero_noise()
    elif mode == 'scatter':
        cfg = Q6NoiseConfig(correlated_bias=False)
    else:
        raise ValueError('unknown_profile')
    q, good, _ = simulate_q6(disp, eye, hidden, np.random.default_rng([case.seed, i, 9]),
                             bias_px=case.bias, config=cfg)
    x = np.arange(eye.shape[1], dtype='i4')[None, :]
    good &= (~hidden) & (q > 0) & (q < CAP) & (x * 64 >= q)
    # This mode is an optimistic control. There was no actual photometric
    # matcher, so every surviving synthetic Q6 is explicitly treated as strong.
    return np.where(good, q, np.uint16(65535)), np.where(good, 0xef, 0).astype('u1')


def burst(case, width, mode, base=B_SHORT):
    if mode not in ('ideal', 'scatter', 'stereo'):
        raise ValueError('unknown_profile')
    if mode == 'stereo' and case.bias:
        # An analytical code offset cannot be injected into matcher output.
        raise ValueError('bias_not_a_camera_effect')
    obs, truth = optics(case, width, base)
    cam, eyes = obs['cam'], obs['eyes']
    target = dict(dims=tuple(truth['dims']), rig_range_mm=float(truth['rig_range_mm']),
                  clipped=bool(truth['clipped']), hidden=bool(case.occluded))
    if mode != 'stereo':
        disp = truth['disp_true_px'].copy()
        hidden = truth['masks']['half_occluded_left']
        if mode == 'scatter':
            # A fixed residual throughout the burst: averaging more frames
            # cannot remove it. No data-derived noise calibration is implied.
            random = np.random.default_rng([case.seed, 177])
            h, w = disp.shape
            field = cv2.resize(random.normal(size=(max(3, h//42), max(3, w//42))),
                               (w, h), interpolation=cv2.INTER_CUBIC)
            disp += .16 * (field - field.mean()) / max(field.std(), 1.e-8)
    del obs, truth
    frames = []
    for i in range(8):
        lr = eye_pair(eyes, case.seed, i)
        if mode == 'stereo':
            q, conf = stereo(lr)
        else:
            q, conf = analytical(lr[0], disp, hidden, case, mode, i)
        frames.append(package(lr, q, conf))
    return tuple(frames), cam, target


def coverage(frame):
    c = frame['conf']
    ok = reliable(frame['disp_q'], c)
    return round(100. * float(ok.mean()), 3), round(100. * float((ok & (c & 192 == 192)).mean()), 3)
