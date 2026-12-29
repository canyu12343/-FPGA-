"""Analytic ray-box intersections. No capture, movie reader, solver or label."""
import os
for env in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ[env] = "1"
import json
import unittest
if __package__:
    from . import sampling as s
else:
    import sampling as s
from sampling import np, wire
s.cv2.setNumThreads(1)


def example(roof=True, sparse=False):
    """An off-centre cuboid with the left and top faces receding in depth."""
    c = dict(fx=1000., fy=1000., cx=440. if roof else 640., cy=360.,
             baseline_mm=79.6 if roof else 70., d_cx=1., width=1280, height=720)
    dx, dy = (106, 46) if sparse else (104, 42)
    x0, x1, y0, y1, z1 = ((795., 1593., 398., 618., 2209.) if roof else
                           (420., 420.+2*dx, 400.-2*dy, 400., 2600.))
    vertices = [[x1 if i & 2 else x0, y0 if i & 1 else y1, z1 if i & 4 else 2000.]
                for i in range(8)]
    box = dict(corners=vertices, method="walls")
    # Independent ray/slab calculation in a small bounding rectangle.
    roi = np.s_[460:700, 760:1250]
    y, x = np.mgrid[roi]
    tx, ty = 1000./(x-c["cx"]), 1000./(y-360.)
    near = np.maximum(np.maximum(x0*tx, y0*ty), 2000.)
    far = np.minimum(np.minimum(x1*tx, y1*ty), z1)
    live = near <= far
    axis = near == (y0*ty if roof else 2000.)
    true = np.rint(64*(c["baseline_mm"]*1000./near+1.)).astype("u2")
    out = []
    phase = 1 if roof else (2 if sparse else 3)
    selected = (x+y)%4 == phase
    for mark in (False, selected, (x+y)%4 == 0 if roof else ~selected):
        q = np.full(s.hd.HD, 65535, "u2")
        q[roi] = np.where(live, true+64*(mark & axis), 65535)
        conf = np.where(q != 65535, 0x82, 0).astype("u1")
        q.flags.writeable = conf.flags.writeable = False
        out.append(dict(disp_q=q, conf=conf))
    return box, c, out


class Sampling(unittest.TestCase):
    def test_sloped_roof(self):
        box, c, held = example()
        report = s.audit(box, c, held)
        json.dumps(report, allow_nan=False)
        self.assertEqual(report["full"]["eligible"], 3069)
        rows = report["full"]["frames"]
        self.assertEqual([v["sampled"]["inliers"] for v in rows], [768, 340, 768])
        self.assertEqual([v["sampled"]["conflict"] for v in rows], [False, True, False])
        self.assertTrue(all(v["population"]["ok"] for v in rows))
        self.assertTrue(all(v["sampled"]["ok"] for v in report["old"]["frames"]))
        self.assertLessEqual(rows[0]["population"]["median_px"], .5/64)
        # End-to-end original witnesses retain the rejection on the second frame.
        full, _ = s.window.support(box, c)
        self.assertEqual([full(f["disp_q"], wire.reliable(f["disp_q"], f["conf"]))["reason"]
                          for f in held], ["ok", "q6_plane_conflict", "ok"])

    def test_two_directions_on_both_sampler_types(self):
        for sampler in ("old", "full"):
            box, c, held = example(False, sampler == "old")
            report = s.audit(box, c, held, axis=2)[sampler]
            self.assertEqual(report["eligible"], 3069)
            self.assertGreater(report["max_phase_gap"]["gap"], .74)
            clean, bad, reverse = report["frames"]
            self.assertEqual(clean["population"]["inliers"], 3069)
            self.assertEqual(bad["population"]["inliers"], 2301)
            self.assertEqual(bad["sampled"]["inliers"], 0)
            self.assertEqual(reverse["population"]["inliers"], 768)
            self.assertEqual(reverse["sampled"]["inliers"], 768)
            self.assertTrue(bad["sampled"]["conflict"] and reverse["population"]["conflict"])

    def test_mask_and_replay(self):
        flags = np.arange(256, dtype="u1")[None, :]
        q = np.array([0, 1, 6143, 6144, 65535], dtype="u2")[:, None]
        np.testing.assert_array_equal(wire.reliable(q, flags),
                                      wire.reliable(q, flags & wire.CONF_LIVE))
        _, _, live = example()
        with self.assertRaisesRegex(ValueError, "replayed_live"):
            s._verify_held([live[0], live[1], live[0]])
        live[0]["conf"] = live[0]["conf"] | 4
        with self.assertRaisesRegex(ValueError, "invalid_live"):
            s._verify_held(live)

    def test_rectified_rays_and_both_rectangle_extents(self):
        box, cam, _ = example()
        lo, hi = np.array([795., 398., 2000.]), np.array([1593., 618., 2209.])
        for delta in (-1.35, .83):
            c = dict(cam, fx=940., fy=1050., d_cx=delta)
            full, _ = s.window.support(box, c)
            self.assertEqual(len(full.faces), 3)
            for f in full.faces:
                axis = (1, 0, 2)[f.axis]
                for eye, radius in ((0, 5), (1, 6)):
                    origin = np.array([eye*c["baseline_mm"], 0., 0.])
                    for dx, dy in ((0, 0), (-radius, -5), (-radius, 5), (radius, -5), (radius, 5)):
                        x, y = f.x-eye*np.rint(f.expected)+dx, f.y+dy
                        ray = np.c_[(x-c["cx"]+eye*delta)/940., (y-360.)/1050., np.ones(len(x))]
                        z = (lo[axis]-origin[axis])/ray[:, axis]
                        hit = origin+ray*z[:, None]
                        self.assertTrue(((hit >= lo-1.e-8) & (hit <= hi+1.e-8)).all())
                        if eye == dx == dy == 0:
                            rx = 940.*(hit[:, 0]-79.6)/z+440.-delta
                            np.testing.assert_allclose(f.x-rx, f.expected, rtol=0., atol=1.e-9)


if __name__ == "__main__":
    unittest.main()
