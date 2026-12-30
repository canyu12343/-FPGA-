"""Small, offline preflight. Does not open a tab, listen or read real data."""
import ctypes as ct
import sys
from pathlib import Path
import unittest
import zlib

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from rim_accelerate import budget


def check(start=False):
    peak = budget.check()
    ram = (ct.c_uint64*13)()
    if (not budget.kernel.K32GetPerformanceInfo(ram, ct.sizeof(ram))
            or ram[5]*ram[10] < (2000 if start else 1540)*budget.MIB):
        raise SystemExit("defer low free physical memory")
    return peak


class Generated(unittest.TestCase):
    def test_masks(self):
        import worker
        from types import SimpleNamespace
        from exercise_motion import server
        source = Path(server.__file__).resolve().parent
        use = ("studio", "location-proof", "frame-packet", "xyz", "packing", "browser-fast", "parcel-desk")
        temporary = {"/"+s+".js": ("text/javascript",(source/(s+".js")).read_bytes()) for s in use}
        worker.assets(SimpleNamespace(assets=temporary))
        for name, (_, data) in temporary.items():
            self.assertNotIn(b"'hardware'", data)
            self.assertIn(b"'generated'", data)
        self.assertIn(b"window.__chain.paint",temporary["/studio.js"][1])

    def test_floor(self):
        import worker
        import chain_score as score
        # Both windows starting at zero and immediately after an exposure matter.
        start = 1.25
        events = {i:start+i*.025 for i in range(600)}
        self.assertEqual(score.floor(events, start, start+15)["min_count"],400)
        del events[290]
        self.assertEqual(score.floor(events, start, start+15)["min_count"],399)
        check()

    def test_source(self):
        import worker
        from generated import Source
        import numpy as np
        check()
        reader = Source()
        seen = set()
        for i in range(1,5):
            crc, xyz, l, h = reader.prepare(i)
            self.assertNotIn((l,h),seen)
            built = np.frombuffer(reader.raw, dtype="u1")
            self.assertEqual(zlib.crc32(built),crc)
            reader.emit(i)
            frame = reader.engine.view.ring[-1]
            self.assertEqual(zlib.crc32(frame["raw"]),crc)
            self.assertEqual(zlib.crc32(frame["xyz8"]),xyz)
            self.assertEqual(frame["raw"],reader.raw.tobytes())
            self.assertEqual(frame["xyz8"],reader.xyz.tobytes())
            seen.add((l,h))
            check()


if __name__ == "__main__":
    if not sys.flags.no_user_site or not sys.dont_write_bytecode:
        raise SystemExit("use -s -B")
    budget.LIMIT=280*budget.MIB
    budget.reserve()
    check(True)
    test=unittest.main(exit=False)
    print("peak",check())
    sys.exit(not test.result.wasSuccessful())
