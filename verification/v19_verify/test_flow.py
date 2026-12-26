"""Small censuses with losses at different stages, camera wrap and partial witnesses."""
import unittest

from flow_account import account


class Reconcile(unittest.TestCase):
    def test_exact(self):
        r=account([88,89,90,91,95,96,97,98,99,100,101], [89,90,95,96,97,99,100], [90,95,97,100],range(89,103))
        self.assertEqual(r,dict(first=90,last=100,span=11,accepted=8,analysed=6,drawn=4,
                    missing_before_accept=3,skipped_analysis=2,skipped_render=2,
                    longest_receive_gap=3,until_frame=94,uart_common=11,
                    uart_all=True,uart_unreceived=3))

    def test_partial_witness(self):
        v=account([8,9,11,14],[8,9,11,14],[9,11,14],[8,9,10,11,14])
        self.assertEqual((v["span"],v["missing_before_accept"],v["uart_common"],v["uart_unreceived"]),
                         (6,3,4,1))
        self.assertFalse(v["uart_all"])

    def test_wrapped(self):
        ids=[0xfffffffe,2]
        r=account(ids,ids,ids)
        self.assertEqual((r["span"],r["missing_before_accept"],r["longest_receive_gap"]),(5,3,3))
        self.assertIsNone(r["uart_all"])

    def test_conflicts(self):
        for rows in [([1,3],[1,2,3],[1,3]),([1,2,3],[1,3],[1,2,3]),([1],[1],[1,1]),
                     ([1,3],[1,3],[3,1]),([],[],[]),([1,3,4],[1,3,4],[1,4,3])]:
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                account(*rows)


if __name__=="__main__":
    unittest.main()
