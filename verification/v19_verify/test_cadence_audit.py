"""Synthetic cadence witnesses with independently chosen delays and clock wraps."""
import copy
import unittest

from cadence_audit import explain, MASK32,MASK64


def sample():
    ids=[(i+MASK32-2)&MASK32 for i in range(7)]
    tick=[(MASK64-540000+675000*i)&MASK64 for i in range(7)]
    rx=[(10.+i*.025+(0.004 if i==6 else 0),ids[i],tick[i],10+i,18.,12.) for i in (0,1,3,4,5,6)]
    pc=[(10.+i*.025+(0.016 if i==6 else .008),ids[i]) for i in (0,1,4,5,6)]
    view=dict(ids=[ids[i] for i in (0,1,6)],keys=[
             "%08x-%016x-%08x"%(ids[i],tick[i],10+i) for i in (0,1,6)])
    flow=dict(missing_before_accept=1,skipped_analysis=1,skipped_render=2,drawn=3,span=7)
    return dict(frequency_hz=27000000,rx=rx,analysed=pc),view,[10.021,10.046,10.17],1.,flow


class Attribution(unittest.TestCase):
    def test_flow(self):
        result=explain(*sample())
        self.assertFalse(result["physical_latency_measured"])
        self.assertEqual(result["stalls_over_100ms"],{"with_rx_gap":1})
        worst=result["worst"]
        self.assertEqual([worst[k] for k in ("gap_ms","camera_ms","arrival_excess_ms",
                          "compute_change_ms","render_change_ms")],[124.,125.,4.,4.,-9.])
        self.assertEqual(worst["between"],[MASK32-1,3])
        self.assertEqual(result["all_holes"],dict(unreceived=1,unanalysed=1,unrendered=2))

    def test_reject(self):
        for change in (
            lambda t,v,s,f:t.update(frequency_hz=1),
            lambda t,v,s,f:t["rx"].reverse(),
            lambda t,v,s,f:t["analysed"].pop(0),
            lambda t,v,s,f:t["analysed"].append(t["analysed"][-1]),
            lambda t,v,s,f:t["rx"].__setitem__(2,t["rx"][0]),
            lambda t,v,s,f:v["keys"].__setitem__(2,"other"),
            lambda t,v,s,f:v["ids"].__setitem__(2,42),
            lambda t,v,s,f:s.__setitem__(1,10.024),
            lambda t,v,s,f:s.__setitem__(2,float("nan")),
            lambda t,v,s,f:f.update(missing_before_accept=2),
            lambda t,v,s,f:f.update(span=8)):
            t,v,s,e,f=copy.deepcopy(sample())
            change(t,v,s,f)
            with self.subTest(change=change),self.assertRaises(ValueError):
                explain(t,v,s,e,f)

    def test_host_delay(self):
        t,v,s,e,f=sample()
        s[1:]=[10.155,10.19]
        got=explain(t,v,s,e,f)
        self.assertEqual(got["stalls_over_100ms"],{"no_skipped_ids":1})
        self.assertEqual(got["worst"]["render_change_ms"],109.)


if __name__=="__main__":
    unittest.main()
