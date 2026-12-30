"""Small projection checks with anisotropic focal length and a tilted floor."""
import math
import unittest

from lateral import upper, rays, verticals, interval, shift, pixels, info_for, assess
from leverage import information, audit


C = dict(cx=634., cy=361., d_cx=2.75, fx=1050., fy=1080., baseline_mm=30.4,
         width=1280, height=720)


def box(yaw=35., roll=.04, x=15.):
    # Camera above the support plane, looking down.
    z=.31
    norm=math.hypot(roll,1.,z)
    n=[-roll/norm,-1./norm,-z/norm]
    h=[1./math.hypot(roll,1.),-roll/math.hypot(roll,1.),0.]
    v=[n[(i+1)%3]*h[(i+2)%3]-n[(i+2)%3]*h[(i+1)%3] for i in range(3)]
    c,s=math.cos(math.radians(yaw)),math.sin(math.radians(yaw))
    u=[c*a+s*b for a,b in zip(h,v)]
    w=[-s*a+c*b for a,b in zip(h,v)]
    center=[x, 12.-roll*x,1750.]
    return dict(corners=[[center[i]+sum(a[i]*size*(.5 if j&bit else -.5)
                          for a,size,bit in zip((n,u,w),(214.,340.,236.),(1,2,4)))
                          for i in range(3)] for j in range(8)])


class Frame(unittest.TestCase):
    def test_same_endpoint_derivative(self):
        for roll in (0., .04, -.09):
            b=box(36.,roll)
            p=b['corners']
            for eye in (0,1):
                total=info_for(C,p,range(0,8,2),eye)
                self.assertAlmostEqual(information(C,b,eye)[1]/total,1.,places=12)
                self.assertAlmostEqual(information(C,b,eye,.5)[1]/total,.25,places=12)
                self.assertEqual(len(rays(C,p,eye)),8)

    def test_continuous_interval(self):
        for roll in (0.,.02,-.12):
            p=box(19.,roll)['corners']
            lo,hi=interval(C,p)
            self.assertLess(lo,0.)
            self.assertGreater(hi,0.)
            for eye in (0,1):
                ceiling=upper(C,p,eye)
                for i in range(21):
                    sample=shift(p,lo+(hi-lo)*i/20.)
                    self.assertLessEqual(info_for(C,sample,range(0,8,2),eye),ceiling*1.0000001)
                    for x,y in pixels(C,sample,eye):
                        self.assertTrue(7.99999<=x<=1272.00001 and 7.99999<=y<=712.00001)
                    self.assertAlmostEqual(information(C,dict(corners=sample),eye)[0],
                                           information(C,dict(corners=p),eye)[0])
            for d in (lo-1.,hi+1.):
                self.assertTrue(any(x<8. or y<8. or x>=1272. or y>=712. for eye in (0,1)
                                    for x,y in pixels(C,shift(p,d),eye)))

    def test_faces_and_union(self):
        self.assertEqual(verticals(C,box(0.,0.)['corners']),())
        self.assertEqual(len(verticals(C,box()['corners'])),3)
        boxes=[box(angle) for angle in (26.,45.,66.)]
        nominal=audit(C,boxes)['estimates']
        for entry in nominal.values():
            self.assertGreater(entry['worst_drop_px'],entry['all_px'])
        result=assess(C,boxes)
        self.assertGreater(result['feasible'],0)
        self.assertFalse(result['hand_motion_approved'])
        values=[result['best_common_px'],*result['extra_travel_mm_lower_px'].values(),
                result['visible_independent_lower_px'],result['ideal_free_shift_lower_px']]
        self.assertEqual(values,sorted(values,reverse=True))

    def test_impossible_faces(self):
        with self.assertRaisesRegex(ValueError,'depth'):
            interval(dict(C,baseline_mm=500.),box()['corners'])
        with self.assertRaisesRegex(ValueError,'plane'):
            audit(C,[box(26.,0.),box(45.,.13),box(66.,.21)])


if __name__=='__main__':
    unittest.main()
