"""Simulate the guided trial observer, no camera, UDP or field samples."""
from http.client import HTTPConnection
import json
from threading import Thread
import unittest

import dev_pixels
from geometry_v11.studio.motion_trial import MASK, CLOCK_MASK, MotionTrial
from geometry_v11.studio.server import Server


class Feed:
    def __init__(self, hz=42):
        self.t = -1/hz
        self.hz = hz
        self.trial = MotionTrial(lambda: self.t)
        self.post(-1, "none")
        self.t = 0.

    def packet(self, i, mode="none"):
        fid = (i-180) & MASK
        ticks = ((i-15)*(642512 if self.hz == 42 else 900000)) & CLOCK_MASK
        frame = dict(frame_id=fid, crc32=(i+97)&MASK, certificate=dict(tick=ticks))
        key = dict(id=fid, crc=frame["crc32"], tick=str(ticks), epoch=99, generation=12, cal=30)
        active = mode in ("pre", "post", "old")
        state = dict(stable=active, plane={} if active else None)
        if active:
            seed = (8*self.hz+7-180) if mode == "post" else (12-180)
            solid = dict(state="live", initial=seed & MASK, frame=fid, crc=key["crc"],
                         support=5, box=dict(fresh=True, dims=[4., 2., 3.]))
        else:
            solid = dict(state="waiting", reason=mode)
        meta = dict(frame=key, tracking=state, solid=solid, origin="hardware", live=True,
                    age_ms=22., rx_generation=3, capture_class=self.hz)
        return frame, meta

    def post(self, i, mode):
        self.t = i/self.hz
        f, m = self.packet(i, mode)
        self.trial.observe(3, (f,), m)

    def run(self, *, old=False, missing=(), residual=False):
        t = self.trial
        op = t.start()
        assert t.start()["state"] == "busy"
        for i in range(20*self.hz):
            self.t = i/self.hz
            if i%6 == 0:
                t.dispatch("pulse", op["sequence"])
            if i in missing:
                continue
            if 1 <= self.t < 5:
                code = "pre"
            elif 8.5 <= self.t < 15:
                code = "old" if old else "post"
            elif 5 <= self.t < 8:
                code = "moved_surface"
            elif self.t >= 17 and residual:
                code = "post"
            else:
                code = "weak_floor_consensus"
            self.post(i, code)
        self.t = 20
        return t.dispatch("pulse", op["sequence"])


class TrialTests(unittest.TestCase):
    def test_both_clocks_and_wrap(self):
        for hz in (30,42):
            stream = Feed(hz)
            r = stream.run()
            self.assertEqual(r["flags"], [])
            self.assertTrue(r["valid"])
            pre, shift, rest, _, empty = r["steps"]
            self.assertEqual(pre["faces"], 4*hz)
            self.assertEqual(shift["reasons"], {"motion": 3*hz})
            self.assertEqual(rest["boxes"], 13*hz//2)
            self.assertEqual(rest["fresh_seed_ms"], 500)
            self.assertEqual(rest["first_ms"], 500)
            self.assertEqual(rest["longest"], rest["boxes"])
            self.assertEqual(empty["boxes"], 0)
            self.assertFalse(r["motion_verified"] or r["stored_images"])
            self.assertEqual(stream.trial.reports()["total"], 1)
            self.assertNotIn("dims", json.dumps(r))
            self.assertNotIn("crc", json.dumps(r))

    def test_earlier_shape_is_not_a_new_seed(self):
        r = Feed().run(old=True, missing={430,431,432}, residual=True)
        a = r["steps"][2]
        self.assertTrue(r["valid"])
        self.assertEqual(a["id_skips"], 3)
        self.assertEqual(a["first_ms"], 500)
        self.assertIsNone(a["fresh_seed_ms"])
        self.assertLess(a["longest"], a["boxes"])
        self.assertEqual(r["steps"][4]["boxes"], 126)
        self.assertIn("gap", Feed().run(missing=set(range(80,99)))["flags"])

    def test_bad_evidence(self):
        for kind in ("replay", "detached", "repeat", "wrong_frame", "receipt", "changed", "missing",
                     "stale", "initial", "support", "nan", "tick", "tick_wrap", "clock", "mixed"):
            with self.subTest(kind=kind):
                x = Feed()
                x.trial.start()
                x.post(0, "none")
                x.t = .3
                x.trial.dispatch("pulse",1)
                x.t = .32
                f, m = x.packet(20, "pre")
                box, solid = m["solid"]["box"], m["solid"]
                if kind=="replay":m.update(live=False, origin="development")
                if kind=="detached":m["rx_generation"]=5
                if kind=="repeat":f,m=x.packet(0)
                if kind=="wrong_frame":solid["frame"]+=1
                if kind=="receipt":solid["crc"]+=1
                if kind=="changed":m["frame"]["cal"]+=1
                if kind=="missing":del m["frame"]
                if kind=="stale":box["fresh"]=False
                if kind=="initial":solid["initial"]=solid["frame"]
                if kind=="support":solid["support"]=1
                if kind=="nan":box["dims"][2]=float("nan")
                if kind=="tick":m["frame"]["tick"]="0"
                if kind=="tick_wrap":m["frame"]["tick"]=f["certificate"]["tick"]=0
                if kind=="clock":m["capture_class"]=30
                if kind=="mixed":del f["certificate"]
                x.trial.observe(3,(f,),m)
                r=x.trial.dispatch("pulse",1)
                self.assertEqual(r["state"],"stopped")
                self.assertFalse(r["valid"])
                self.assertEqual(r["steps"][0]["boxes"],0)

    def test_abandon(self):
        x = Feed()
        self.assertEqual(MotionTrial().start()["state"], "no_stream")
        x.trial.start()
        self.assertEqual(x.trial.dispatch("stop",3)["state"],"stale")
        x.t=1.1
        self.assertEqual(x.trial.dispatch("pulse",1)["flags"],["guide"])
        x.post(50,"none")
        x.trial.start()
        self.assertEqual(x.trial.dispatch("stop",2)["flags"],["cancel"])
        x.trial.start()
        self.assertEqual(x.trial.reports()["recent"][-1]["flags"],["shutdown"])

    def test_local_service(self):
        for online in (False, True):
            x=Feed()
            with Server(object() if online else None, None, None, 0, trial=x.trial) as srv:
                thread=Thread(target=srv.serve_forever,kwargs={"poll_interval":.01},daemon=True)
                thread.start()
                def send(path,origin=srv.origin,body=b""):
                    conn=HTTPConnection("127.0.0.1",srv.server_port,timeout=2.)
                    try:
                        conn.request("POST","/motion/"+path,body,
                                     {"X-OmniStereo":"studio-v11","Origin":origin})
                        r=conn.getresponse()
                        return json.loads(r.read())["state"] if r.status==200 else r.status
                    finally:
                        conn.close()
                try:
                    self.assertEqual(send("start","http://invalid"),403)
                    self.assertEqual(send("start",body=b"bad"),403)
                    self.assertEqual(send("start?override"),404)
                    self.assertEqual(send("start"),"active" if online else 404)
                    self.assertEqual(send("pulse/1"),"active" if online else 404)
                    self.assertEqual(send("stop/1"),"stopped" if online else 404)
                finally:
                    srv.shutdown()
                    thread.join()


if __name__=="__main__":
    unittest.main()
