"""Numerical invariants only. No camera, recording or grading data."""
import unittest

if __name__=='__main__':
    from real_runtime import start
    start()

import real_height as p

np=p.np
cam=dict(fx=632.,fy=627.,cx=319.,cy=240.,baseline_mm=30.,d_cx=.3)


def flat(sign=0.,distances=(800.,1350.,2140.)):
    obs=[]
    for k,z in enumerate(distances):
        x=np.full((27+7*k,),145./z)
        q=x*cam['fx']*cam['baseline_mm']/145.+sign
        obs.append((x,np.tile(q,(8,1))))
    return obs


class Controls(unittest.TestCase):
    def test_bias_sign(self):
        for s in (-.52,0.,.52):
            data=flat(s)
            self.assertAlmostEqual(p.shared(data,cam,'contrast'),145.)
            nominal=p.shared(data,cam,'common')
            if s:
                self.assertLess((nominal-145.)*s,0)
            else:
                self.assertAlmostEqual(nominal,145.)

    def test_asymmetric(self):
        first=flat(.1)
        second=flat(.1)
        a,b=first[1]
        second[1]=(np.tile(a,9),np.tile(b,(1,9)))
        for d in (first,second):
            d[0][1][:,7]+=15.
        for mode in p.BRANCHES:
            self.assertAlmostEqual(p.shared(first,cam,mode),p.shared(second,cam,mode))

    def test_veto(self):
        with self.assertRaisesRegex(ValueError,'poor_contrast'):
            p.shared(flat(.1,(850.,855.,850.)),cam,'contrast')
        with self.assertRaisesRegex(ValueError,'unsafe_offset'):
            p.shared(flat(1.4),cam,'contrast')
        with self.assertRaisesRegex(ValueError,'short_support'):
            p.shared([None]*3,cam,'common')
        data=flat()
        for _,q in data:
            q[4:]/=1.05
        for mode in p.BRANCHES:
            with self.assertRaisesRegex(ValueError,'half_disagreement'):
                p.shared(data,cam,mode)

    def test_projection(self):
        a=np.array([[0.,-145.,0.],[220.,0.,0.],[0.,0.,90.]])
        xyz=np.array([-60.,100.,970.])+((np.arange(8)[:,None]&[1,2,4])!=0)@a
        base=p.measure.geometry([220.,90.,145.],xyz,cam)
        for scale in (.97,1.065):
            out=p.rescale(base,145.*scale,cam)
            self.assertTrue(np.allclose(out['left'],base['left']))
            self.assertTrue(np.allclose(out['xyz'],xyz.mean(axis=0)*scale))
            self.assertFalse(np.allclose(out['right'],base['right']))
            self.assertAlmostEqual(out['volume_cm3']/base['volume_cm3'],scale**3)
            self.assertFalse(out['accuracy_verified'])
        with self.assertRaisesRegex(ValueError,'large_scale'):
            p.rescale(base,145.*1.10,cam)


if __name__=='__main__':
    program=unittest.main(exit=False)
    print('peak',p.room())
    raise SystemExit(not program.result.wasSuccessful())
