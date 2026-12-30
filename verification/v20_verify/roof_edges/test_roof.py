"""Analytic surfaces and adversarial bilateral lines. No captures or labels."""
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest import TestCase, main
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "software" / "host_pc"))
from geometry_v11.v20 import roof_edges as r
from geometry_v11.v20.roof_edges import observe


def wall(y=170., *, one=False, reverse=False, many=False, byte=False):
    cam=dict(fx=600.,fy=600.,cx=180.,cy=150.,baseline_mm=30.,d_cx=.3)
    row=np.arange(310)[:,None]
    def view(center):
        signal=90./(1.+np.exp(np.clip((row-center)/.7,-50,50)))
        if many:
            signal+=90./(1.+np.exp(np.clip((row-center-6.)/.7,-50,50)))
        return np.broadcast_to(signal+21.,(310,360)).copy().astype(np.uint8 if byte else 'f')
    a,b=view(170.), view(y)
    if one:b.fill(57.)
    if reverse:b=255.-b
    return Obj(cam=cam,eyes=[a,b])


def feature(s):
    base=np.array([-110.,80.,1200.])
    result={}
    h=r.line(s,base,np.array([0.,-1.,0.]),np.array([1.,0.,0.]),220.,37.,22.,details=result)
    return h,result


def plateau(fraction=.0, strip=False):
    degrees=.65
    axes=np.array([[-np.cos(degrees),0,np.sin(degrees)],
                   [np.sin(degrees),0,np.cos(degrees)],[0,-1,0]])
    u,v=np.indices((15,15)).reshape(2,-1)/20+.15
    height=np.full(len(u),135.)
    height[:int(len(u)*fraction)]=82.
    if strip: u[:]=.42
    xyz=np.array([0.,420.,930.])+np.column_stack((u*190.,v*103.,height))@axes
    s=Obj(ground=Obj(h=420.,n=axes[2]),rays=xyz/xyz[:,2:],fb=20000.,code=20000./xyz[:,2])
    return Obj(s=s,basis=np.eye(3),h=80,l=-90,b=30,
               rib=lambda _: (degrees,0.,s.fb/930.,.01,None),spans=lambda *a: (190.,103.,0))


class Geometry(TestCase):
    def test_projection_dcx(self):
        p=np.array([[0.,10.,1000.]])
        d=r.project(p,wall().cam,0)-r.project(p,wall().cam,1)
        np.testing.assert_allclose(d,[[18.3,0.]],rtol=0,atol=1e-8)

    def test_both_scales_and_types(self):
        for flag in (False,True):
            h,rec=feature(wall(byte=flag))
            self.assertAlmostEqual(h,40.,delta=.24)
            self.assertEqual(rec["support"],4)

    def test_one_eye_or_inverted_or_duplicate(self):
        for sample in (wall(one=True),wall(reverse=True),wall(174.),wall(many=True)):
            with self.assertRaises(ValueError):feature(sample)

    def test_plateau_not_highest(self):
        panel=r.plane(plateau(.18))
        self.assertAlmostEqual(panel.height,135.,delta=.05)
        with self.assertRaises(ValueError):
            r.plane(plateau(strip=True))

    def test_both_shoulders_mandatory(self):
        p=Obj(height=28.,sigma_mm=.5)
        self.assertAlmostEqual(observe.creases(p,[28.,28.],[1.,1.]),28.)
        for vec in ([28.],[28.,40.],[33.,33.]):
            with self.assertRaises(ValueError):
                observe.creases(p,vec,[1.,1.])

    def test_every_vertex_in_both_eyes(self):
        rows=[dict(edges=[{"sign":1} for j in range(4)]) for k in range(3)]
        xy=np.zeros((3,2,8,2))
        xy[2,1,7,:]=.3
        self.assertLess(observe.consistent(rows,xy),.5)
        xy[0,1,7,:]=-.1
        with self.assertRaises(ValueError):
            observe.consistent(rows,xy)
        xy.fill(0.)
        rows[2]["edges"][1]["sign"]=-1
        with self.assertRaises(ValueError):
            observe.consistent(rows,xy)

    def test_nonrepeating_disabled_partial(self):
        blank=object.__new__(observe.Roof)
        blank.reject="unverified"
        with self.assertRaisesRegex(ValueError,"unverified"):
            blank.ends()


if __name__=="__main__":
    main()
