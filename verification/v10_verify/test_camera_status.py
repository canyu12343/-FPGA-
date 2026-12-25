"""Check mixed A539/A53B/A54D streams including byte slips and wrap."""
import binascii
from pathlib import Path
import struct
import sys
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[2]))
from software.host_pc.geometry_v10.camera_status import Parser, parse, decode


def with_crc(body):
    return body+struct.pack("<H",binascii.crc_hqx(body,65535))


def image(n, header=0xc1, code=0xc0000000 | (0x78 << 20) | 0x2abc):
    return with_crc(struct.pack("<HIIHHBB",0x4da5,n,code,96*192,85*192,1,2)
                    + (0x902383).to_bytes(3,"little") + bytes([33,0x91,header]))


class Camera(unittest.TestCase):
    def test_fragmented(self):
        status = struct.pack("<HBBIihHI",0x39a5,0xb8,0,123,-82,0,2,1)
        echo = with_crc(b"\xa5\x3b"+bytes(20))
        raw = b"\x21"+image(0xffffffff)+status+echo+image(0)
        p=Parser()
        records=[x for b in raw for x in p.push(bytes([b]))]
        a,r=parse(raw)
        self.assertEqual(records,a)
        self.assertEqual(a[1]["dt_cyc"],-82)
        self.assertEqual(a[0]["fg_pixels"],0x2383)
        self.assertEqual(a[0]["loc_errors"],9)
        self.assertEqual(r["committed_gaps"],{})
        self.assertEqual(r["counters"],dict(discard=1,status=1,echo=1,commit=2))
        self.assertEqual(r["medians"]["y_l"],96)
        self.assertEqual(r["meter"]["dark"],2)
        self.assertEqual(r["meter"]["support"],2)
        self.assertEqual(r["flags"]["union_find"],2)
        self.assertEqual(r["flags"]["label_overflow"],2)
        self.assertEqual(r["last"]["gain_code"],120)
        self.assertEqual(r["last"]["exposure_q4"],0x2abc)

    def test_wait(self):
        w = (12<<72)|(0x350b<<56)|(34<<48)|(35<<40)|(2<<38)|(2<<36)|(8<<32)|(6<<28)|(0x92<<20)
        raw = with_crc(struct.pack("<HII",0x4da5,2,0)+w.to_bytes(11,"little")+b"\xc0")
        a,r=parse(raw)
        self.assertEqual(a[0]["vts_corrections"],12)
        self.assertEqual(a[0]["first_bad_addr"],0x350b)
        self.assertEqual(a[0]["init_errors"],8)
        self.assertEqual(a[0]["join_flags"],6)
        self.assertEqual(a[0]["control"],0x92)
        self.assertNotIn("count",r)

    def test_corruption(self):
        raw=image(10)+image(11)[:-1]+image(12)+image(13,0xc2)+image(15)+image(16)[:9]
        records,r=parse(raw)
        self.assertEqual([k["pair"] for k in records],[10,12,15])
        self.assertEqual(r["committed_gaps"],dict(skipped_ids=3))
        self.assertGreater(r["counters"]["crc_error"],0)
        self.assertEqual(r["counters"]["malformed"],1)
        self.assertEqual(r["partial"],9)
        for n in (0, 0x4000, 0xc010b13f, 0xffffffff):
            with self.assertRaises(ValueError):
                decode(image(1, code=n))
if __name__=="__main__":
    unittest.main()
