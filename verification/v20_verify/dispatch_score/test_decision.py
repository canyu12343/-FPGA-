from unittest import TestCase, main
from decision import assess, inspect, truth


class Gate(TestCase):
    def test_keep_height(self):
        self.assertEqual(truth([170,120,225], False), 'A')
        self.assertEqual(truth([170,120,225], True), 'B')

    def test_least_clearance(self):
        self.assertEqual(truth([290.,200.,150.], True), 'A')
        self.assertEqual(truth([290.,200.,150.00001], True), 'B')
        self.assertEqual(truth([599.,330.,300.], False), 'unfit')
        self.assertEqual(truth([601.,50.,25.], False), 'oversize')

    def test_wrong_orientation(self):
        r = [225., 120., 170.]
        self.assertEqual(truth(r, False), 'A')
        a = assess(r, 'turnGuard','A',[(0,1,2)])
        self.assertEqual((a['unsafe'], a['optimal'], a['gap_mm']), (True,False,-20))
        self.assertTrue(assess(r,'turnGuard','B',[(0,1,2)])['larger'])

    def test_tampered_margin(self):
        p = dict(kind='A',vertical=2,oriented=[290,160,90],slack=[0,40,60])
        self.assertEqual(inspect([290,160,90],p,'turnBare'), ((0,1,2),))
        with self.assertRaisesRegex(ValueError,'different_rule'):
            inspect([290,160,90],p,'turnGuard')
        p['slack'][0]=1
        with self.assertRaisesRegex(ValueError,'unknown_pose'):
            inspect([290,160,90],p,'turnBare')

    def test_refusal_not_success(self):
        a = assess([270,160,110],'turnGuard','review',())
        self.assertFalse(a['sent'] or a['optimal'])


if __name__ == '__main__':
    main()
