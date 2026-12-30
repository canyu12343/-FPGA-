"""Analytic controls. No measurements or labels."""
from pathlib import Path
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'range_move'))
from real_runtime import budget,room
if __name__=='__main__':
    if not sys.dont_write_bytecode:
        raise SystemExit('use -B')
    budget.LIMIT=144*budget.MIB
    budget.reserve()
    room()
from experiment_seat import np,placement
from placement import measure,lines

cam=dict(fx=615.,fy=628.,cx=322.,cy=238.,baseline_mm=30.4,d_cx=.14)
up=np.array([.005,-.94,-.32])
up/=np.linalg.norm(up)
fwd=np.cross(up,[1.,0.,0.])
fwd/=np.linalg.norm(fwd)
u=np.cross(fwd,up)*.8+fwd*.6
v=np.cross(up,u)
foot=fwd*1180.-up*393.
a=foot+(lines.COEFFICIENTS-[0,.5,.5])@np.stack([up*181.,u*310.,v*130.])
box=measure.geometry([310.,130.,181.],a,cam)


class Unit(unittest.TestCase):
    def test_analytic(self):
        for i,delta in enumerate(np.eye(3)*1.e-3):
            jac=placement.linearize(a,cam)
            diff=lines.projection(a+delta,cam)-lines.projection(a-delta,cam)
            np.testing.assert_allclose(jac[:,:,:,i],diff/2.e-3,atol=1.e-9)

    def test_exact(self):
        for k in placement.PLACEMENTS:
            model=placement.place(cam,up,393.,box,k)
            np.testing.assert_allclose(model['corners'],a,atol=1.e-10)
            self.assertEqual(model['dims'],box['dims'])

    def test_shift(self):
        for h in (391.,396.):
            cost={}
            for k in placement.PLACEMENTS:
                model=placement.place(cam,up,h,box,k)
                pts=np.array(model['corners'])
                self.assertEqual(model['volume_cm3'],box['volume_cm3'])
                np.testing.assert_allclose(pts-pts[0],a-a[0],atol=1.e-10)
                np.testing.assert_allclose(pts[::2]@up,-h,atol=1.e-10)
                ids=placement.visible(a,cam)
                cost[k]=np.linalg.norm(lines.projection(a[ids],cam)-lines.projection(pts[ids],cam))
            self.assertLessEqual(cost['pixels'],min(cost['foot'],cost['center'])+1.e-9)

    def test_hard_refusal(self):
        for k in placement.PLACEMENTS:
            for n,h in ((-up,393.),(up,-393.),(up,773.)):
                with self.assertRaises(ValueError):
                    placement.place(cam,n,h,box,k)
        with self.assertRaises(ValueError):
            placement.place(cam,up,393.,box,'unsupported')


if __name__=='__main__':
    program=unittest.main(exit=False)
    print(room())
    raise SystemExit(not program.result.wasSuccessful())
