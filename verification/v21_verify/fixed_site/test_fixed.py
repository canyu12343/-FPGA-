"""Empty-station controls without recordings. No repository data required."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
import os

for k in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS','NUMEXPR_NUM_THREADS'):
    os.environ[k] = '1'
sys.path.insert(0,str(Path(__file__).resolve().parents[3]/'software/host_pc'))
from geometry_v11.v21.fixed_site import alignment as a,region

np, cv2 = a.np,a.cv2
cv2.setNumThreads(1)


class Checks(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(88)
        img = cv2.GaussianBlur(rng.integers(32,223,(480,640),dtype='u1'),(5,5),.82)
        self.empty = a.small((img,np.roll(img,-16,axis=1)))
        self.q = np.full((480,640),16*64,np.uint16)
        self.all = np.ones_like(img,dtype=bool)
        self.above = np.zeros_like(self.all)
        self.s = SimpleNamespace(foreground=lambda *unused:(self.above,~self.above))

    def test_aligned_identity_and_empty(self):
        changes, error = a.difference(self.empty,self.empty)
        self.assertLess(error,.01)
        self.assertEqual(sum(np.count_nonzero(x) for x in changes),0)
        with self.assertRaisesRegex(ValueError, 'no_paired_change'):
            region.locate(self.s,self.q,self.all,changes)

    def test_exposure_and_rigid_translation(self):
        c = tuple(cv2.convertScaleAbs(np.roll(x,2,axis=1),alpha=.91,beta=5)
                  for x in self.empty)
        changes, error = a.difference(c,self.empty)
        self.assertLess(error,1.)
        self.assertLess(max(np.mean(x) for x in changes),.01)

    def test_no_self_or_other_camera(self):
        n = np.array([0.,-1.,0.])
        x,y = (a.Context(self.empty,n,380.,.7,(f,)) for f in (632.,642.))
        with self.assertRaisesRegex(ValueError,'no_station_peer'):
            a.select(x,[x,y])

    def test_no_features(self):
        blank = (np.zeros((240,320),'u1'),)*2
        with self.assertRaisesRegex(ValueError,'insufficient_static_features'):
            a.transform(blank,blank)

    def test_correspondence(self):
        d = [np.zeros((240,320),'f4') for _ in range(2)]
        self.above[130:290,210:360] = True
        d[0][65:145,105:180] = 1.
        with self.assertRaisesRegex(ValueError,'no_paired_change'):
            region.locate(self.s,self.q,self.all,d)
        d[1][65:145,97:172] = 1.
        proposal = region.locate(self.s,self.q,self.all,d)
        self.assertTrue(proposal.mask[200,280])
        self.assertFalse(proposal.mask[180,90])
        self.assertEqual(proposal.seed,150*160)
        self.assertTrue(np.all(self.q==1024))
        self.above[130:290,410:560] = True
        d[0][65:145,205:280] = 1.
        d[1][65:145,197:272] = 1.
        with self.assertRaisesRegex(ValueError,'multiple_changes'):
            region.locate(self.s,self.q,self.all,d)


if __name__=='__main__':
    unittest.main()
