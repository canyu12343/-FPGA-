"""Compare split E99 replies with the ordinary body on an isolated loopback socket."""
import binascii
from contextlib import closing
from http.client import HTTPConnection
import json
import struct
from threading import Thread
import time
from types import SimpleNamespace
import unittest

from dev_roll import ROOT
from geometry_v11.studio import server
from geometry_v11.studio.stream import Stream


class TestSplit(unittest.TestCase):
    def setUp(self):
        rx = SimpleNamespace(closed=False, read=lambda now: (7, (1,), 0., {}))
        self.panel = Stream(rx, SimpleNamespace(wire=SimpleNamespace(epoch=99), capture_class=42))
        self.raw = bytes(range(256))*(640*480*7//256)
        self.xyz = bytes([0, 3, 2, 6, 0, 5, 0, 9])*(1599*8)
        crc = binascii.crc32(self.raw)
        self.key = "%08x-%016x-%08x" % (102, 2**64-1, crc)
        self.packet = dict(raw=self.raw, xyz8=self.xyz, cfg_epoch=99, xyz_count=3258,
                           xyz_crc=binascii.crc32(self.xyz), frame_id=102, crc32=crc)
        self.meta = dict(key=self.key, frame=dict(id=102, epoch=99, crc=crc),
                         live=True, origin="hardware")

    def fresh(self, **overrides):
        self.panel.publish((7, dict(self.packet, seconds=time.perf_counter()),
                            dict(self.meta, **overrides)))

    def test_parts(self):
        self.fresh()
        hdr, (a,b) = self.panel.head(with_points="split")
        self.assertIs(a, self.raw)
        self.assertIs(b, self.xyz)
        self.assertEqual(self.panel.head(with_points=True)[1], a+b)
        self.assertEqual(hdr["key"], self.key)
        self.assertEqual(self.panel.head(self.key, 0., with_points="split"), (None, None))
        self.panel.publish((6, dict(self.packet, seconds=time.perf_counter()), self.meta))
        self.assertIsNone(self.panel.head(with_points="split")[1])
        self.panel.publish((7, dict(self.packet, seconds=time.perf_counter()-.31), self.meta))
        self.assertIsNone(self.panel.head(with_points="split")[1])

    @staticmethod
    def unpack(body):
        n, = struct.unpack_from("<I", body)
        hdr = json.loads(body[4:n+4])
        for key in ("held_ms", "age_ms"):
            hdr.pop(key)
        return hdr, body[4+n:]

    def test_loopback(self):
        with server.Server(self.panel, None, None, port=0) as srv:
            th = Thread(target=srv.serve_forever, args=(.02,), daemon=True)
            th.start()
            try:
                with closing(HTTPConnection("127.0.0.1", srv.server_port, timeout=4)) as client:
                    def get(q, status=200, auth=True):
                        client.request('GET', '/live?'+q, headers={"X-OmniStereo":"studio-v11"} if auth else {})
                        response = client.getresponse()
                        data = response.read()
                        self.assertEqual(response.status, status)
                        self.assertEqual(int(response.getheader('Content-Length')),len(data))
                        self.assertEqual(response.getheader('Cache-Control'), 'no-store')
                        self.assertEqual(response.getheader('Cross-Origin-Resource-Policy'), 'same-origin')
                        self.assertEqual(response.getheader('X-OmniStereo-Frame'),
                                         self.key if q=="lead=1" and status==200 else None)
                        return data
                    get("lead=1", 403, auth=False)
                    self.fresh()
                    before = self.unpack(get(""))
                    self.fresh()
                    after = self.unpack(get("lead=1"))
                    self.assertEqual(after, before)
                    self.assertEqual(after[1], self.raw+self.xyz)
                    self.fresh()
                    get("after="+self.key+"&lead=1", 204)
                    self.fresh(key='bad key')
                    get('lead=1', 500)
                    self.assertEqual(self.panel.sent, 2)
            finally:
                srv.shutdown()
                th.join(2.)
            self.assertFalse(th.is_alive())


if __name__=="__main__":
    unittest.main()
