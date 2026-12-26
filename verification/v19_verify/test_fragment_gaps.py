"""Analytical fragment maps and a real receiver, without an assigned camera."""
import unittest
from random import Random

from test_compact import compact,fixture,new,vectors,submit


class TestFragments(unittest.TestCase):
    def test_patterns(self):
        random = Random(88541)
        for size in (1280,1600):
            for removed in ([1],[1,81],[0,159,160],[1,size-1],range(64),
                            *[random.sample(range(size),n) for n in (4,16,26,128,512,size-1)]):
                frame = bytearray([1])*size
                for index in removed:
                    frame[index] = 0
                gap = compact.FragmentGaps()
                gap.observe(frame,len(removed),True)
                c = gap.totals
                self.assertEqual(c["bursts"],sum(index-1 not in removed for index in removed))
                self.assertEqual(c["missing_tail"],int(size-1 in removed))
                self.assertEqual(c["missing_packets"],len(removed))
                self.assertEqual(sum(v for k,v in c.items() if k.startswith("bucket_")),1)
                for width in (40,80,160,256):
                    expected = len({n%width for n in removed})==len(removed)
                    self.assertEqual(c[f"ideal_{width}"],int(expected))
        with self.assertRaises(RuntimeError):
            compact.FragmentGaps().observe(bytes([1,1,0]),2,True)

    def test_real_receiver(self):
        geom,grid = fixture()
        inputs = [vectors(geom,grid,i,900000+642513*i)[0] for i in range(1,6)]
        for mode in compact.MODES:
            rx = new(geom,grid,mode)
            one,two,three,four,five = (packets[mode] for packets in inputs)
            submit(rx,one[200:],2.,step=256)
            submit(rx,two[:5]+two[6:85]+two[86:],2.03,step=256)
            submit(rx,three[:-1],2.06,step=256)
            submit(rx,four,2.09,step=256)
            submit(rx,five[:2],2.12,step=256)
            rx.dec.expire(3.)
            self.assertEqual(rx.dec.validated,1)
            self.assertEqual(rx.dec.counts['timeout'],1)
            counts = rx.details()['fragment_gaps']
            self.assertEqual((counts['boundary'],counts['interior'],counts['missing_tail']),(1,2,1))
            self.assertEqual((counts['missing_packets'],counts['bursts']),(3,3))
            self.assertEqual((counts['ideal_80'],counts['ideal_160']),(1,2))
            self.assertEqual(rx.dec.bad_packets,203)


if __name__ == "__main__":
    unittest.main()
