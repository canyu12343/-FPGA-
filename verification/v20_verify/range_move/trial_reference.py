"""Paired synthetic controls for stationary-tile contrast. One worker, no files."""
import os
import sys
from pathlib import Path
import unittest
if __name__ != '__main__' or not sys.dont_write_bytecode or sys.argv[1:] not in ([],['--compare']):
    raise SystemExit('use python -s -B -X utf8 trial_reference.py [--compare]')
for key in ("OPENBLAS_NUM_THREADS","MKL_NUM_THREADS","OMP_NUM_THREADS"):
    os.environ[key]="1"
sys.path.insert(1,str(Path(__file__).resolve().parent.parent/"turn_depth"))
import check as limit
limit.serial()
import numpy as np
from evaluate import measure, outcome, score, Test
import fit
import render
import background


def simulate_static(rng, drift, b):
    # Independent angular locations, one per tile. Only known during rendering.
    shape = (3,8,384)
    depth = rng.uniform(5.,40.,shape[-1])
    noise = rng.normal(0.,.20,shape)
    q = np.rint((depth+drift[:,:,None]+b+noise)*64)
    bad = rng.integers(0,100,shape)
    return np.where(bad<22,0,np.where(bad>=98,rng.integers(64,94*64,shape),q)).astype(np.uint16)


class Check(unittest.TestCase):
    def test_dc(self):
        q = np.arange(384,dtype=np.uint16)+600
        shift = (np.arange(24,dtype=np.uint16)*2).reshape(3,8,1)
        w = np.r_[np.arange(24.)*2].reshape(3,8)
        np.testing.assert_allclose(background.centered(q+shift),(w-w.mean())/64.,atol=1.e-10)
        np.testing.assert_allclose(background.centered(q+shift+100),(w-w.mean())/64.,atol=1.e-10)

    def test_missing(self):
        q=np.full((3,8,384),500,dtype=np.uint16)
        q[0,:4]=0
        with self.assertRaisesRegex(ValueError,'missing_reference'):
            background.centered(q)

    def test_independent(self):
        d,gt=render.make(2,False,True,clean=True)
        x=fit.optical(d.xy,d.principal,d.focal)
        r,u=fit.observations(x,d.sites,d.principal,d.focal)
        q=np.full((3,8,384),500,dtype=np.uint16)
        q[1,:,::2]+=20
        with self.assertRaisesRegex(ValueError,'reference_conflict'):
            background.correct(x,r,u,d,q)


def simulate_cases():
    for stress in ('main','drift','weak','local'):
        for i in range(12):
            limit.room(False)
            for hd in (False,True):
                for bias in (-.2,0.,.2):
                    per_stop=stress in ('drift','local')
                    extra=dict(independent=per_stop,edge_error=.55 if stress=='weak' else .20)
                    old,first_label=render.make(i,hd,False,bias,**extra)
                    prior,_=measure(old)
                    rng=np.random.default_rng(122770+i+int(hd)*76)
                    tiles=[]
                    def receive(frame,full,b):
                        tiles.append(simulate_static(rng,frame if stress=='local' else full,b))
                    d,label=render.make(i,hd,True,bias,with_anchor=receive,**extra)
                    np.testing.assert_array_equal(old.raw[[0,2]],d.raw[[0,2]])
                    np.testing.assert_array_equal(label.center[2],first_label.center[2])
                    shape=fit.optical(d.xy,d.principal,d.focal)
                    r,u=fit.observations(shape,d.sites,d.principal,d.focal)
                    args=(shape,r,u,d.raw,d.focal,d.baseline)
                    initial=fit.metric(*args,offset=True)
                    fixed=fit.metric(*args,offset=False)
                    why={}
                    try:
                        decision=background.correct(shape,r,u,d,tiles[0])
                        e,f=decision.free,decision.guarded
                        active=decision.selected
                    except ValueError as exc:
                        if str(exc) not in ('missing_reference','reference_conflict'):
                            raise
                        why['EF']=str(exc)
                        e=f=fixed
                        active=False
                    result={k:outcome(v,label) for k,v in zip('ACDEF',(prior,fixed,initial,e,f),strict=True)}
                    yield (stress,i,hd,bias,label.limit,result,why),active


if not unittest.TextTestRunner().run(unittest.TestSuite(
   unittest.defaultTestLoader.loadTestsFromTestCase(t) for t in (Test,Check))).wasSuccessful():
    raise SystemExit(1)
if '--compare' in sys.argv:
    pairs=list(simulate_cases())
    assert len(pairs)==288
    for s in ('main','drift','weak','local'):
        data=[row for row,active in pairs if row[0]==s]
        print("selected",s, [sum(active for row,active in pairs if row[0]==s and row[3]==b)
                            for b in (-.2,0.,.2)])
        score(s,data,'ACDEF')
        score(s+' no bias',[r for r in data if r[3]==0.],'AEF')
    for hd in (False,True):
        score('720p' if hd else 'VGA',[row for row,_ in pairs if row[0]=='main' and row[2]==hd],'ADF')
    for distance in (1,2,3):
        score('Anchor '+str(distance),[r for r,_ in pairs if r[0]=='main' and r[1]%3+1==distance],'ADF')
print('peak',limit.room(False))
