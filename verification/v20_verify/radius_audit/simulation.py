"""Independent circular-tangent forward construction, with no sensor files."""
import numpy as np
import tangent as t


def camera(factor=1.):
    return dict(fx=586.*factor, fy=580.*factor, cx=318.*factor, cy=242.*factor,
                d_cx=-.75*factor, baseline_mm=30.4)


def nominal(angle, z, x=0.):
    c, s = np.cos(angle), np.sin(angle)
    return t.Pose(np.array([x, 35., z]), np.array([[0., -1., 0.], [c, 0., -s], [s, 0., c]]),
                  np.array([230., 110.]))


def _circle_normal(c, signs, radius):
    """Two exact tangents to a circle in the horizontal cross section.
    Choose by quadrant, independently of the estimator's radius column.
    """
    length = np.linalg.norm(c)
    t.need(length > radius >= 0., 'bad_tangent')
    radial = c/length
    tangent = np.array([-radial[1], radial[0]])
    offset = radius/length
    options = [-offset*radial+s*np.sqrt(1.-offset**2)*tangent for s in (-1., 1.)]
    valid = [n for n in options if np.min(n*signs) > 0.]
    t.need(len(valid) == 1, 'silhouette_role_change')
    return valid[0]


def observe(box, cam, lines, *, radius=0., widths=(0., 0.), bias=0., cx=0.,
            translation=(0., 0.), yaw=0.):
    """Return only signed line offsets. No fitting or output selection here."""
    center = box.center+np.asarray(translation)@box.axes[1:]
    size = box.span+widths
    t.need(size.min() > 2.*radius, 'impossible_radius')
    horizontal = (np.cos(yaw)*box.axes[1:] +
                  np.sin(yaw)*np.cross(box.axes[0], box.axes[1:]))
    observed = []
    for row in lines:
        observer = np.array([row.eye*cam['baseline_mm'], 0., 0.])
        signs = np.array(row.signs)
        local = horizontal@(center-observer)
        c = local+signs*(size*.5-radius)
        n2 = _circle_normal(c, signs, radius)
        n = n2@horizontal
        # Exact plane through the camera projects to an image line. Locate
        # its intersection with the *nominal* outward image normal.
        m = n[:2]/[cam['fx'], cam['fy']]
        denom = m@row.normal
        t.need(denom > 0., 'flipped_silhouette')
        constant = n@(row.point-observer)/row.point[2]-m[0]*row.eye*cx
        observed.append(-constant/denom+bias)
    return np.asarray(observed)


def fixture(kind, *, factor=1.):
    """All cases share nominal windows. Only the generator sees the changes."""
    cam = camera(factor)
    scenes = [nominal(a, z, x) for z in (580., 1450.)
              for a, x in zip((0., .34, .67, 1.02, 1.36), (-20., 12., 7., -16., 18.), strict=True)]
    mats, values = [], []
    for k, scene in enumerate(scenes):
        rows = t.rays(scene, cam)
        mats.append(t.design(rows))
        settings = {
            'sharp': {},
            'edge_bias': dict(bias=-.25),
            'right_cx': dict(cx=.20),
            'pose_only': dict(translation=(.35*np.sin(k), -.65*np.cos(k)),
                              yaw=np.deg2rad(.15*np.sin(2*k+.1))),
            'rounded': dict(radius=2.),
            'mixed': dict(radius=2., bias=-.25, cx=.20, widths=(.35, -.55),
                          translation=(.35*np.sin(k), -.65*np.cos(k)),
                          yaw=np.deg2rad(.15*np.sin(2*k+.1))),
            'mixed_noisy': dict(radius=2., bias=-.25, cx=.20, widths=(.35, -.55),
                                translation=(.35*np.sin(k), -.65*np.cos(k)),
                                yaw=np.deg2rad(.15*np.sin(2*k+.1))),
        }
        y = observe(scene, cam, rows, **settings[kind])
        if kind == 'mixed_noisy':
            # Shared pose error plus distinct stereo-line components.
            noise = np.random.default_rng(8040+k)
            y += noise.normal(0., .30)+noise.normal(0., .40, len(y))
        values.append(y)
    return tuple(mats), tuple(values)


def compare():
    results = {}
    # The estimator receives identical designs for every case at the same
    # sampling scale. The enlarged control is deliberately non-VGA.
    for kind in ('sharp', 'edge_bias', 'right_cx', 'pose_only', 'rounded', 'mixed',
                 'mixed_noisy', 'rounded_high_sampling'):
        x, y = fixture('rounded', factor=40.) if kind == 'rounded_high_sampling' else fixture(kind)
        results[kind] = dict(fixed=t.challenge(x, y, pose_free=False),
                             variable=t.challenge(x, y, pose_free=True))
    return results
