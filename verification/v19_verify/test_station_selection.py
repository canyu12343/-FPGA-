"""Hardware-free tests for choosing a verified receiver and confirming it again.

Stub the physical proof constructor. No shells, sockets, cameras, serial ports
or real station configuration are touched. Temporary metadata only.
"""
from contextlib import ExitStack
from copy import deepcopy
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import selection as s

OLD = "proof19_20260101_125000_123453"
NEW = "proof19_20260101_130000_123454"
T = "trial19_20260101_120000_201"
CANDIDATE = "osr2_guard42_20260101_110000_051234_s2"


class Selection(unittest.TestCase):
    def setUp(self):
        stack = ExitStack()
        self.addCleanup(stack.close)
        self.root = Path(stack.enter_context(TemporaryDirectory())).resolve(strict=True)
        self.active = self.root/"active_station.json"
        stack.enter_context(patch.multiple(s, OUT=self.root, ACTIVE=self.active,
                                           RESULTS=self.root))
        self.session = stack.enter_context(patch.object(s,"session",return_value=(None,)*3))
        self.run = stack.enter_context(patch("prove_live.run",return_value=dict(
            hardware_matches=True,proof_name=NEW)))
        (self.root/T).mkdir()
        (self.root/T/"result.txt").touch()
        self.value = dict(binding=dict(wired=T,run=CANDIDATE,transport="OSR2"),
                          hardware_matches=True,hardware_errors={},accuracy_verified=False,
                          matched=126,validated=126,rate=dict(delivered_hz=32.9))
        self.write(OLD,self.value)
        self.write(NEW,self.value)
        s.choose(OLD)
        self.entry = s.selected()
        self.before = self.active.read_bytes()
        self.session.reset_mock()

    def write(self,name,value):
        folder = self.root/name
        folder.mkdir(exist_ok=True)
        (folder/"summary.json").write_text(json.dumps(value), encoding="utf-8")

    def interrupt(self,kind="load"):
        d = self.root/"trial19_20260101_140000_303"
        d.mkdir(exist_ok=True)
        p = d/(kind+".tcl")
        p.touch()
        t = (self.root/T/"result.txt").stat().st_mtime_ns + 2000000000
        os.utime(p,ns=(t,t))

    def unchanged(self):
        self.assertEqual(self.active.read_bytes(),self.before)

    def test_proof(self):
        for field,x in [("matched",125),("hardware_errors",{"crc":1}),
                        ("matched",0),("accuracy_verified",True),
                        ("hardware_matches",False),("rate",dict(delivered_hz=29.99))]:
            v=deepcopy(self.value)
            v[field]=x
            self.write(NEW,v)
            with self.subTest(field=field,x=x), self.assertRaises(ValueError):
                s.choose(NEW)
            self.unchanged()
        self.session.assert_not_called()

    def test_protocol(self):
        for mut in [dict(transport="OSC9"),dict(run=CANDIDATE.replace("_guard42","")),
                    dict(run="v0"),dict(wired="../bad")]:
            v=deepcopy(self.value)
            v["binding"].update(mut)
            self.write(NEW,v)
            with self.subTest(mutation=mut), self.assertRaises(ValueError):
                s.choose(NEW)
            self.unchanged()

    def test_metadata_change(self):
        self.write(OLD,dict(self.value,rate=dict(delivered_hz=39.0)))
        with self.assertRaises(ValueError):
            s.selected()
        self.unchanged()

    def test_failed_uart(self):
        self.run.return_value=dict(hardware_matches=False)
        with self.assertRaises(ValueError):
            s.refresh(self.entry)
        self.unchanged()

    def test_scan_only(self):
        self.interrupt("scan")
        s.refresh(self.entry)
        self.run.assert_called_once_with(T,seconds=20,reader="iocp")
        self.session.assert_called_once_with(NEW)
        self.assertEqual(s.selected()["proof"],NEW)

    def test_interruption(self):
        self.interrupt()
        with self.assertRaises(ValueError):
            s.refresh(self.entry)
        self.run.assert_not_called()
        self.unchanged()

    def test_interruption_during_proof(self):
        self.session.side_effect=lambda name:self.interrupt()
        with self.assertRaises(ValueError):
            s.choose(NEW)
        self.unchanged()


if __name__=="__main__":
    unittest.main()
