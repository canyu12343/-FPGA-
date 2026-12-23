"""Offline test. No real CreateFileW, ReadFile, WriteFile or device discovery."""
import ctypes as ct
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import hdmi_uart_win as uart
import hdmi_guard_port as guard


class Fake:
    _k32=None
    def __init__(self,base):
        self.DCB=base.DCB
        self._k32=self
        self.closed=False
        self.handle=11
        self.writes=[]
        self.state=self.DCB()
        self.state.DCBlength=ct.sizeof(self.DCB)
        self.ignored=False
        self.short=False
        self.wire=bytearray()

    def Win32Serial(self,name,baud,timeout_ms):
        if name!="COM9" or baud not in (921600,115200) or timeout_ms!=70:raise ValueError("port")
        self.state.BaudRate=baud
        self.state.StopBits=0
        return self

    def close(self):
        if self.closed:raise ValueError("duplicate close")
        self.closed=True

    def read(self,n):
        result=bytes(self.wire[:min(n,9)])
        del self.wire[:len(result)]
        return result

    def GetCommState(self,h,state):
        if h!=11 or self.closed:raise ValueError("handle")
        ct.memmove(state,ct.byref(self.state),ct.sizeof(self.DCB))
        return 1

    def SetCommState(self,h,state):
        if not self.ignored:ct.memmove(ct.byref(self.state),state,ct.sizeof(self.DCB))
        return 1

    def WriteFile(self,h,src,n,count,_):
        if h!=11 or self.closed:raise ValueError("handle")
        data=ct.string_at(src,n)
        self.writes.append(data)
        count._obj.value=n-int(self.short)
        if n==16 and data[:2]==b"\xa5\x5e":
            op=data[8]
            answer=b"\xa5\x5f"+data[8:9]+data[10:12]+bytes([0x10|(op&15),op&15])+bytes(15)
            valid=answer+guard.crc(answer)
            bad=valid[:-1]+bytes([valid[-1]^1])
            self.wire.extend(b"\xa5\x39"+bytes(18)+bad+valid)
        return 1


class Check(unittest.TestCase):
    def setUp(self):
        # Load type declarations only. Neither the kernel nor a serial device
        # is passed to open_port. Every device operation is mocked.
        self.backend=Fake(uart._native())
        prior=patch.object(uart,"_native",return_value=self.backend)
        self.native=prior.start()
        self.addCleanup(prior.stop)
        mock=patch.object(uart.subprocess,"run",return_value=SimpleNamespace(returncode=0))
        self.probe=mock.start()
        self.addCleanup(mock.stop)

    def test_guard(self):
        with uart.open_port(921600) as p:
            for phase in (0,1):
                for rgb in (888,444,222):
                    for quiet in (0,1):
                        op=guard.mode(phase,rgb,quiet)
                        out=guard.exchange(p,op)
                        self.assertEqual((out["phase"],out["rgb"],out["quiet"]),(phase,rgb,bool(quiet)))
                        self.assertEqual(self.backend.writes[-1],guard.encode(op,out["nonce"]))
        self.assertEqual(len(self.backend.writes),12)
        self.assertTrue(self.backend.closed)
        self.assertEqual(self.backend.state.StopBits,2)
        with self.assertRaises(RuntimeError):p.read(10)

    def test_lite(self):
        with uart.open_port(115200) as p:
            payload=bytes(range(256))
            self.assertEqual(p.write(payload),256)
            self.assertEqual(self.backend.writes,[payload])
            self.assertEqual(p.read(20),b"")
        self.assertEqual(self.backend.state.BaudRate,115200)
        self.assertEqual(self.backend.state.StopBits,2)
        p.close()

    def test_deny(self):
        with self.assertRaises(ValueError):uart.open_port(230400)
        self.probe.assert_not_called()
        self.probe.return_value.returncode=1
        with self.assertRaises(RuntimeError):uart.open_port(921600)
        self.native.assert_not_called()
        self.assertIn("VID_10C4&PID_EA60",self.probe.call_args.args[0][-1])

    def test_refuse_wrong_stop(self):
        self.backend.ignored=True
        with self.assertRaises(RuntimeError):uart.open_port(921600)
        self.assertEqual(self.backend.writes,[])
        self.assertTrue(self.backend.closed)

    def test_no_retry(self):
        self.backend.short=True
        with self.assertRaises(RuntimeError):
            with uart.open_port(921600) as p:guard.exchange(p,0x40)
        self.assertEqual(len(self.backend.writes),1)
        self.assertTrue(self.backend.closed)


if __name__=="__main__":unittest.main()
