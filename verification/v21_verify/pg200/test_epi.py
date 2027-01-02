"""Synthetic unit checks, separate from the physical cohort."""
import unittest

from camera import np,cv2,package,eye_pair
from geometry_v11.panels import Rejected
from geometry_v11.v21 import epipolar as epi


def pair(width,dy):
    h,w = (480,640) if width==640 else (720,1280)
    rng = np.random.default_rng(17)
    src = cv2.GaussianBlur(rng.integers(16,230,(h,w),dtype='u1'),(5,5),.92)
    mat = np.array([[1.,0.,-16.],[0.,1.,dy]])
    other = cv2.warpAffine(src,mat,(w,h),flags=cv2.INTER_CUBIC,borderMode=cv2.BORDER_REFLECT101)
    q, c = np.full((h,w),16*64,'u2'),np.full((h,w),0xef,'u1')
    return [package(eye_pair((src,other),471,t),q,c) for t in (0,7)]


class TestEpi(unittest.TestCase):
    def test_displacement(self):
        for w,d in ((640,.375),(1280,-.375),(640,0.)):
            a,b=pair(w,d)
            audit=epi.scan(a,b)
            self.assertIsNotNone(audit.shift,str(audit))
            self.assertAlmostEqual(audit.shift,d,delta=.065)
            self.assertEqual(audit.review,d!=0.)
            self.assertLessEqual(audit.tiles,(w//80)*(a.shape[0]//80))

    def test_missing_and_repeated(self):
        a,b=pair(640,.2)
        with self.assertRaises(Rejected):
            epi.scan(a,a)
        f=b.copy()
        f['raw_left']=a['raw_left']
        f.flags.writeable=False
        with self.assertRaises(Rejected):
            epi.scan(a,f)
        for x in (a,b):
            x.flags.writeable=True
            x['conf']=0
            x.flags.writeable=False
        result=epi.scan(a,b)
        self.assertIsNone(result.shift)
        self.assertEqual(result.status,'too_little_texture')

    def test_method_and_held_veto(self):
        a = np.array([[i,j,.35] for i in range(4) for j in range(5)])
        b = a.copy()
        b[:,2] *= -1.
        self.assertEqual(epi.decide((a,b),(a,a)).status,'spatial_or_method_conflict')
        self.assertEqual(epi.decide((a,a),(a,b)).status,'time_conflict')

    def test_cell_cap(self):
        p = np.array([[12.,12.,.2]]*90 + [[150.,150.,-.08]]*4+[[77.,160.,2.]])
        np.testing.assert_allclose(epi.cells(p,(480,640)),[[0.,0.,.2],[1.,1.,-.08]])
        with self.assertRaises(Rejected):
            epi.cells(np.array([[700.,360.,.35]]),(480,640))


if __name__=='__main__':
    unittest.main()
