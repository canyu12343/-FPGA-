"""Win64 low-memory comparison of three-pose strategies. Synthetic only."""
import sys
import os
import unittest
from pathlib import Path
from collections import Counter
from statistics import median

if __name__ == "__main__":
    if sys.argv[1:] not in ([], ["--compare"]) or not sys.dont_write_bytecode:
        raise SystemExit("use python -s -B -X utf8 evaluate.py [--compare]")
    for key in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS"):
        os.environ[key]="1"
    sys.path.insert(1,str(Path(__file__).resolve().parent.parent/"turn_depth"))
    import check as limit
    limit.serial()
import numpy as np
import fit
import render


def measure(data):
    model = fit.optical(data.xy,data.principal,data.focal)
    x,valid = fit.observations(model,data.sites,data.principal,data.focal)
    for control in (False,True):
        try:
            yield fit.metric(model,x,valid,data.raw,data.focal,data.baseline,offset=control)
        except ValueError as exc:
            if str(exc) not in ('no_parallax','nonphysical_scale'):
                raise
            yield str(exc)


class Test(unittest.TestCase):
    def test_recover_perspective(self):
        for slide in (False,True):
            for i in (0,1,2):
                d,gt=render.make(i,True,slide,clean=True)
                s=fit.optical(d.xy,d.principal,d.focal)
                self.assertLess(s.residual_px,1.e-6)
                a,b=measure(d)
                self.assertLess(max(abs(a.sides/gt.dims-1)),.001)
                self.assertLess(np.linalg.norm(a.center_mm-gt.center,axis=1).max(),3.)
                if slide:
                    self.assertGreater(s.near_depth_change,.3)
                    self.assertLess(max(abs(b.sides/gt.dims-1)),.002)
                    self.assertLess(abs(b.bias_px),.02)

    def test_q6_bias(self):
        for bias in (-.20,.20):
            d,gt=render.make(1,False,True,bias,clean=True)
            a,b=measure(d)
            self.assertGreater(max(abs(a.sides/gt.dims-1)),.01)
            self.assertLess(max(abs(b.sides/gt.dims-1)),.003)
            self.assertLess(abs(b.bias_px-bias),.02)

    def test_reject(self):
        d,_=render.make(0,False,True)
        d.raw[1,2]=0
        with self.assertRaisesRegex(ValueError,'not_enough_native'):
            tuple(measure(d))
        d.xy[1,1] = d.xy[1,0]
        with self.assertRaisesRegex(ValueError,'short_edge'):
            tuple(measure(d))

    def test_sensors(self):
        a,_=render.make(3,False,False)
        b,_=render.make(3,False,False,.20)
        np.testing.assert_array_equal(a.xy,b.xy)
        np.testing.assert_array_equal(a.sites,b.sites)
        np.testing.assert_array_equal(a.raw==0,b.raw==0)
        self.assertGreater(np.count_nonzero(a.raw!=b.raw),50)
        self.assertEqual(a.raw.dtype,np.dtype("uint16"))


def outcome(model,label):
    side_error = 100*np.abs(model.sides/label.dims-1)
    volume = 100*abs(model.sides.prod()/label.dims.prod()-1.)
    last = 100*abs(np.linalg.norm(model.center_mm[-1])/np.linalg.norm(label.center[-1])-1)
    return [side_error.max(),volume,last,max(*side_error,volume,last),model.spread]


def generate():
    # 12 distinct boxes, two renderings per box, matched offsets and held stress.
    for i in range(12):
        limit.room(False)
        for hd in (False,True):
            for stress,kw in [('main',{}), ('drift',dict(independent=True)),
                              ('weak',dict(edge_error=.55))]:
                for bias in (-.20,0.,.20):
                    limit_pct=(1.5,2.,3.)[i%3]
                    result,why={},{}
                    for slide,names in [(False,'AB'),(True,'CD')]:
                        try:
                            data,label=render.make(i,hd,slide,bias,**kw)
                            values=tuple(measure(data))
                            assert label.limit==limit_pct
                            for name,model in zip(names,values,strict=True):
                                if isinstance(model,str):
                                    result[name]=[float('inf')]*4+[0.]
                                    why[name]=model
                                else:
                                    result[name]=outcome(model,label)
                        except ValueError as exc:
                            if str(exc) not in ('cropped','short_edge','left_geometry','unobservable',
                                'behind','bad_intersection','not_enough_native','no_parallax','nonphysical_scale'):
                                raise
                            why[names]=str(exc)
                            for name in names:
                                result[name]=[float('inf')]*4+[0.]
                    yield (stress,i,hd,bias,limit_pct,result,why)


def score(tag,batch,arms="ABCD"):
    print(tag,len(batch),'refused',dict(Counter(k+':'+v for *_,r in batch for k,v in r.items())))
    for arm in arms:
        values=[r[arm] for *_,r,why in batch]
        passed=np.array([v[:4] < np.full(4,lim) for (*_,lim,r,why),v in zip(batch,values,strict=True)])
        hit=passed[:,3]
        base=np.array([r['A'][3]<lim for *_,lim,r,why in batch])
        num=sorted(t[1] for t in values)
        print(arm,'sides/V/center/all',*passed.sum(0),
              'gain/loss',int((hit&~base).sum()),int((~hit&base).sum()),
              's50/v50/v90/c50/spread', *(round(v,4) for v in
              (median(row[0] for row in values),median(num),num[int(np.ceil(.90*len(num)))-1],
               median(row[2] for row in values),median(row[4] for row in values))))


if __name__ == "__main__" and not unittest.TextTestRunner().run(unittest.defaultTestLoader.loadTestsFromTestCase(Test)).wasSuccessful():
    raise SystemExit(1)
if __name__ == "__main__" and "--compare" in sys.argv:
    data=list(generate())
    assert len(data)==216
    for stress in ('main','drift','weak'):
        pool=[row for row in data if row[0]==stress]
        score(stress,pool)
        for bias in (-.20,0.,.20):
            score(stress+' '+str(bias),[r for r in pool if r[3]==bias])
    for hd in (False,True):
        score('720p' if hd else 'VGA',[r for r in data if r[0]=='main' and r[2]==hd])
    for distance in (1,2,3):
        score('Anchor '+str(distance),[r for r in data if r[0]=='main' and r[1]%3+1==distance])
if __name__ == "__main__":
    print("peak",limit.room(False))
