"""Synchronous COM9 8N2 for approved HDMI test builds only.

Import is inert. open_port checks the USB identity and returns an exclusive
handle. The caller checks the loaded firmware and validates complete frames.
No automatic command retry, DTR/RTS toggling or pyserial dependency.
"""
import ctypes as ct
from ctypes import wintypes
import importlib.util
from pathlib import Path
import subprocess


def _identity():
    cmd=r"""$ErrorActionPreference='Stop'
    $a=@(Get-CimInstance Win32_SerialPort -Filter "DeviceID='COM9'")
    if($a.Count -ne 1 -or $a[0].PNPDeviceID -notmatch '^USB\\VID_10C4&PID_EA60\\'){exit 1}"""
    p=subprocess.run(["pwsh.exe","-NoProfile","-NonInteractive","-Command",cmd],
                     capture_output=True,timeout=45,creationflags=0x08000000)
    if p.returncode:raise RuntimeError("expected PG200 USB serial device on COM9")


def _native():
    location=Path(__file__).resolve().parents[2]/"software/host_pc"/"serial_win32.py"
    if location.resolve(strict=True)!=location:raise ValueError("redirected Win32 transport")
    spec=importlib.util.spec_from_file_location("pg200_hdmi_serial",location)
    m=importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    m._k32.WriteFile.argtypes=[wintypes.HANDLE,ct.c_void_p,wintypes.DWORD,
                               ct.POINTER(wintypes.DWORD),ct.c_void_p]
    m._k32.WriteFile.restype=wintypes.BOOL
    return m


class _Port:
    def __init__(self,baud,backend):
        self.backend=backend
        self.port=backend.Win32Serial("COM9",baud=baud,timeout_ms=70)
        try:
            dcb=self._state()
            # 2 = TWOSTOPBITS. The old receive-only transport uses 1 stop.
            dcb.BaudRate=baud
            dcb.ByteSize=8
            dcb.Parity=0
            dcb.StopBits=2
            dcb.fFlags=1
            if not backend._k32.SetCommState(self.port.handle,ct.byref(dcb)):
                raise ct.WinError(ct.get_last_error())
            rb=self._state()
            if (rb.BaudRate,rb.ByteSize,rb.Parity,rb.StopBits,rb.fFlags)!=(baud,8,0,2,1):
                raise RuntimeError("COM9 rejected 8N2 binary, no command sent")
        except BaseException:
            self.close()
            raise

    def _state(self):
        value=self.backend.DCB()
        value.DCBlength=ct.sizeof(value)
        if not self.backend._k32.GetCommState(self.port.handle,ct.byref(value)):
            raise ct.WinError(ct.get_last_error())
        return value

    def read(self,n):
        if self.port is None:raise RuntimeError("closed")
        if type(n) is not int or not 0<n<=131072:raise ValueError("invalid read size")
        return self.port.read(n)

    def write(self,data):
        if self.port is None:raise RuntimeError("closed")
        if type(data) is not bytes or not 0<len(data)<=4096:raise ValueError("invalid write buffer")
        sent=wintypes.DWORD(0)
        buf=ct.create_string_buffer(data,len(data))
        if not self.backend._k32.WriteFile(self.port.handle,buf,len(data),ct.byref(sent),None):
            raise ct.WinError(ct.get_last_error())
        if sent.value!=len(data):raise RuntimeError("short serial write, no retry")
        return sent.value

    def __enter__(self):
        if self.port is None:raise RuntimeError("closed")
        return self

    def close(self):
        previous,self.port=self.port,None
        if previous is not None:previous.close()

    def __exit__(self,*args):
        self.close()


def open_port(baud):
    if type(baud) is not int or baud not in (115200,921600):raise ValueError("unsupported rate")
    _identity()
    return _Port(baud,_native())
