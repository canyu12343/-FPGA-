"""Timing controls. Standard-library only, no cameras or numerical modules."""
from pathlib import Path
from types import SimpleNamespace as NS
import sys
import unittest

HERE=Path(__file__).resolve().parent
sys.path[:0]=[str(HERE),str(HERE.parents[2]/'software/host_pc')]
from chain_score import transport


class Meter(unittest.TestCase):
    def setUp(self):
        self.labels={}
        self.p=NS(begin=7.3,rx=[],identity=[],pc=[],xyz_identity=[],cube=[])
        self.pipe=NS(auto=NS(kernels=None),side=None,chosen=[],written=[])
        self.c=dict(before=[[500,500,.5,7.3]]*8,after=[[12500,12500,12.5,7.3]]*8,
                    rows=[],peak_kib=0,empty=0)
        for i in range(1,441):
            t=1+(i-1)/40
            crc=i+500
            self.labels[i]=(t,t,.01,crc,123,i,33)
            self.p.rx.append((t,i))
            self.p.identity.append((i*675000,crc))
            self.p.pc.append((t+.002,i))
            self.p.cube.append((t+.002,i))
            self.p.xyz_identity.append((i,3,4,99,5,123,99))
            self.pipe.chosen.append((t+.003,i))
            self.pipe.written.append((t+.004,i))
            self.c['rows'].append([i,crc,'%08x-%016x-%08x'%(i,i*675000,crc),
                123,5,3,4,99,i,33,1000*t+4,1000*t+5,1000*t+6,True,2])

    def measure(self,eyes='noisy'):
        return transport(1,12,self.labels,self.p,self.pipe,self.c,dict(seconds=11,eyes=eyes),tick=675000)

    def test_complete(self):
        r=self.measure()
        self.assertEqual((r['planned'],r['skipped_slots']),(440,0))
        self.assertFalse(r['hardware'] or r['viewport'])
        for s in r['stages'].values():
            self.assertEqual((s['count'],s['min_count']),(440,400))

    def test_fresh_vs_model(self):
        self.c['rows'][110][-1]=248
        self.c['rows'][130][-2]=False
        self.p.cube.pop(130)
        r=self.measure()['stages']
        self.assertEqual([r[k]['min_count'] for k in ('verified','fresh','current_model')],[400,399,398])

    def test_frozen_and_mismatched_models(self):
        with self.assertRaisesRegex(ValueError,'unexpected host model'):
            self.measure('frozen')
        self.p.cube.clear()
        with self.assertRaisesRegex(ValueError,'model proof mismatch'):
            self.measure()
        for r in self.c['rows']:
            r[-2]=False
        self.assertEqual(self.measure('frozen')['stages']['current_model']['count'],0)

    def test_q6_or_xyz_or_generation(self):
        for j in (1,3,4,5,6,7,8,9):
            with self.subTest(j=j):
                self.c['rows'][20][j]+=1
                with self.assertRaisesRegex(ValueError,'identity'):
                    self.measure()
                self.c['rows'][20][j]-=1

    def test_clock_coverage(self):
        for name,at in [('before',1200),('after',11999)]:
            keep=self.c[name]
            self.c[name]=[[at,at,at/1000,7.3]]*8
            with self.assertRaisesRegex(ValueError,'short transport'):
                self.measure()
            self.c[name]=keep

    def test_drop_last(self):
        self.c['rows'].pop()
        with self.assertRaisesRegex(ValueError,'incomplete reads'):
            self.measure()

    def test_duplicate(self):
        self.c['rows'].insert(1,self.c['rows'][0])
        with self.assertRaisesRegex(ValueError,'duplicated'):
            self.measure()

    def test_causality(self):
        self.pipe.written[0]=(1.,1)
        with self.assertRaisesRegex(ValueError,'sender log'):
            self.measure()


if __name__=='__main__':
    unittest.main()
