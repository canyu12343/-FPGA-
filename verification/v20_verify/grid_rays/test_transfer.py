"""The recovered address, Q4 displacement and sign are separate invariants."""
from dataclasses import dataclass
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[3]/"software/host_pc"))
import numpy as np
from geometry_v11.optics.adjust import Packet
from geometry_v11.joint.bundle import Interior
from transfer import offsets, corrected


@dataclass
class Stroke:
    target: np.ndarray


class Differential(unittest.TestCase):
    def setUp(self):
        samples = Interior([0,1,2], np.array([[.1,.1,1.,2.]]), np.array([6.25]),
                           np.ones(1), (0,0,1))
        self.cam = dict(fx=600.,fy=500.,cx=320.,cy=240.,d_cx=-.125)
        self.packet = Packet(Stroke(np.array([[[299.,205.]],[[290.,205.]]])), samples,
                             SimpleNamespace(cam=self.cam))

    def test_physical_pixels(self):
        visited = []
        def grid(x, y, i):
            visited.append((x.item(),y.item(),i))
            return np.full_like(x, [.05,-.03][i]),np.full_like(x, [.04,-.01][i]),x>0
        delta = offsets(self.packet, grid)
        self.assertEqual(visited,[(380.,290.,0),(373.875,290.,1),
                                  (299.,205.,0),(290.,205.,1)])
        a, b = [corrected(self.packet, delta, sign) for sign in (1,-1)]
        np.testing.assert_allclose(a.samples.code,[6.33])
        np.testing.assert_allclose(a.samples.ray,[[.1+.05/600., .1+.04/500., 1., 2.]])
        np.testing.assert_allclose(a.stroke.target,[[[299.05,205.04]],[[289.97,204.99]]])
        for field in ("code","ray"):
            v = getattr(self.packet.samples,field)
            np.testing.assert_allclose(getattr(a.samples,field)+getattr(b.samples,field),2*v)
        np.testing.assert_allclose(self.packet.samples.code,[6.25])
        np.testing.assert_allclose(self.packet.samples.ray,[[.1,.1,1.,2.]])
        self.assertIs(a.samples.inverse_sigma,self.packet.samples.inverse_sigma)
        self.assertIs(b.chart,self.packet.chart)

    def test_missing_right_not_clipped(self):
        with self.assertRaisesRegex(ValueError, "outside_registered_grid"):
            offsets(self.packet,lambda x,y,i:(x*0,y*0,x<350 if i else x>0))

    def test_refuse_unquantized(self):
        self.packet.samples.code[0] += .002
        with self.assertRaisesRegex(ValueError, "not_native_disparity"):
            offsets(self.packet,None)

    def test_zero_delta_identity(self):
        obs = offsets(self.packet,lambda x,y,i:(x*0,y*0,x>0))
        new = corrected(self.packet,obs,1)
        np.testing.assert_array_equal(new.samples.ray,self.packet.samples.ray)
        np.testing.assert_array_equal(new.stroke.target,self.packet.stroke.target)
        np.testing.assert_array_equal(new.samples.code,self.packet.samples.code)


if __name__ == "__main__":
    unittest.main()
