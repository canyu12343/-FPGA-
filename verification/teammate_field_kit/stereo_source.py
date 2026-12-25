#!/usr/bin/env python3
"""
stereo_source.py — 独立双目图像采集接口 (支持 COM9 串口 / 本地双目文件夹 / 合成自测)
串口、目录模式独立运行。osv8 还需要相邻 software/host_pc/udp_cam_v8.py。
支持：
  - source="osv8"  : 真实千兆网帧，使用 software/host_pc/udp_cam_v8.py
  - source="serial" : Pango 200 dual_ov5640_uart_top 921600 8N2 串口实流 (160x120)
  - source="dir"    : 读取 VGA(640x480) 或 720p(1280x720) 实时导出文件夹内的最新成对图片
                      (支持 L_*.png + R_*.png 或 latest_L.png + latest_R.png)
  - source="synth"  : 离线自测模式（不连硬件也可验证脚本逻辑与角点/标定闭环）
"""
import ctypes
from ctypes import wintypes
import struct
import time
from pathlib import Path
import site
import sys

if site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())

import cv2
import numpy as np


MAGIC = b"\xAA\x55\xD2\x01"
PKT_LEN = 38418
SERIAL_W = 160
SERIAL_H = 120
SERIAL_IMG_BYTES = SERIAL_W * SERIAL_H


def _build_crc16_lut():
    lut = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if (c & 0x8000) else ((c << 1) & 0xFFFF)
        lut.append(c)
    return tuple(lut)


_CRC16_LUT = _build_crc16_lut()


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    lut = _CRC16_LUT
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ lut[((crc >> 8) ^ b) & 0xFF]
    return crc


GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
PURGE_RXCLEAR = 0x0008  # 切勿在 CP210x 上使用 PURGE_RXABORT！


class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wintypes.DWORD), ("BaudRate", wintypes.DWORD), ("fFlags", wintypes.DWORD),
        ("wReserved", wintypes.WORD), ("XonLim", wintypes.WORD), ("XoffLim", wintypes.WORD),
        ("ByteSize", wintypes.BYTE), ("Parity", wintypes.BYTE), ("StopBits", wintypes.BYTE),
        ("XonChar", ctypes.c_char), ("XoffChar", ctypes.c_char), ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char), ("EvtChar", ctypes.c_char), ("wReserved1", wintypes.WORD),
    ]


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD), ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD), ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


_k32 = ctypes.windll.kernel32
_k32.CreateFileW.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE]
_k32.CreateFileW.restype = wintypes.HANDLE
_k32.CloseHandle.argtypes = [wintypes.HANDLE]
_k32.CloseHandle.restype = wintypes.BOOL
_k32.GetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
_k32.GetCommState.restype = wintypes.BOOL
_k32.SetCommState.argtypes = [wintypes.HANDLE, ctypes.POINTER(DCB)]
_k32.SetCommState.restype = wintypes.BOOL
_k32.SetCommTimeouts.argtypes = [wintypes.HANDLE, ctypes.POINTER(COMMTIMEOUTS)]
_k32.SetCommTimeouts.restype = wintypes.BOOL
_k32.SetupComm.argtypes = [wintypes.HANDLE, wintypes.DWORD, wintypes.DWORD]
_k32.SetupComm.restype = wintypes.BOOL
_k32.PurgeComm.argtypes = [wintypes.HANDLE, wintypes.DWORD]
_k32.PurgeComm.restype = wintypes.BOOL
_k32.ReadFile.argtypes = [wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
_k32.ReadFile.restype = wintypes.BOOL


class Win32Serial:
    def __init__(self, port: str = "COM9", baud: int = 921600, timeout_ms: int = 200):
        dev = f"\\\\.\\{port}" if not port.startswith("\\\\.\\") else port
        h = _k32.CreateFileW(dev, GENERIC_READ | GENERIC_WRITE, 0, None, OPEN_EXISTING, 0, None)
        if h == INVALID_HANDLE_VALUE or h == 0:
            err = ctypes.get_last_error()
            raise OSError(f"无法打开串口 {port} (WinError {err})，请检查是否拔插或被其他软件占用")
        self.handle = h
        _k32.SetupComm(h, 131072, 4096)
        dcb = DCB()
        dcb.DCBlength = ctypes.sizeof(DCB)
        if not _k32.GetCommState(h, ctypes.byref(dcb)):
            self.close()
            raise OSError(f"GetCommState({port}) 失败")
        dcb.BaudRate = int(baud)
        dcb.ByteSize = 8
        dcb.Parity = 0
        dcb.StopBits = 0
        dcb.fFlags = 0x0001
        if not _k32.SetCommState(h, ctypes.byref(dcb)):
            self.close()
            raise OSError(f"SetCommState({port}@{baud}) 失败")
        to = COMMTIMEOUTS(20, 0, int(timeout_ms), 0, 100)
        _k32.SetCommTimeouts(h, ctypes.byref(to))
        _k32.PurgeComm(h, PURGE_RXCLEAR)

    def purge_rx(self):
        if self.handle:
            _k32.PurgeComm(self.handle, PURGE_RXCLEAR)

    def read(self, n: int = 16384) -> bytes:
        if not self.handle:
            return b""
        buf = ctypes.create_string_buffer(n)
        got = wintypes.DWORD(0)
        ok = _k32.ReadFile(self.handle, buf, n, ctypes.byref(got), None)
        return buf.raw[: got.value] if ok else b""

    def close(self):
        if self.handle:
            _k32.CloseHandle(self.handle)
            self.handle = None


class DualOV5640Parser:
    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.packets_ok = 0
        self.invalid_headers = 0

    def feed(self, chunk: bytes):
        if chunk:
            self.buf.extend(chunk)
        frames = []
        while True:
            idx = self.buf.find(MAGIC)
            if idx < 0:
                if len(self.buf) > 3:
                    del self.buf[:-3]
                break
            if idx > 0:
                del self.buf[:idx]
            if len(self.buf) < PKT_LEN:
                break
            pkt = bytes(self.buf[:PKT_LEN])
            rx_crc = struct.unpack_from("<H", pkt, PKT_LEN - 2)[0]
            if rx_crc != crc16_ccitt(pkt[: PKT_LEN - 2]):
                self.crc_errors += 1
                del self.buf[:4]
                continue
            del self.buf[:PKT_LEN]
            self.packets_ok += 1
            fid, w, h, flags, skew_ms, c1_fr, c2_fr = struct.unpack_from("<HHHBBHH", pkt, 4)
            cam1 = np.frombuffer(pkt, dtype=np.uint8, count=SERIAL_IMG_BYTES, offset=16).reshape((SERIAL_H, SERIAL_W)).copy()
            cam2 = np.frombuffer(pkt, dtype=np.uint8, count=SERIAL_IMG_BYTES, offset=16 + SERIAL_IMG_BYTES).reshape((SERIAL_H, SERIAL_W)).copy()
            if (w,h)!=(SERIAL_W,SERIAL_H) or flags&15!=3:
                self.invalid_headers += 1
                continue
            frames.append({
                "frame_id": int(fid), "width": int(w), "height": int(h), "flags": int(flags),
                "cam1_ok": bool(flags & 1), "cam2_ok": bool(flags & 2),
                "ae_locked": bool(flags & 16), "flip_hw": bool(flags & 32),
                "skew_ms": round(skew_ms * 1.21, 1),
                "cam1": cam1, "cam2": cam2,
            })
        return frames


class StereoSource:
    """统一读取 N 帧静止双目图像的工具封装。"""
    def __init__(self, mode: str = "serial", port: str = "COM9", baud: int = 921600,
                 watch_dir: str = "", synth_size: tuple = (640, 480)):
        self.mode = mode
        self.port = port
        self.baud = baud
        self.watch_dir = Path(watch_dir) if watch_dir else None
        self.synth_size = synth_size
        self.ser = None
        self.parser = DualOV5640Parser()
        self._synth_idx = 0
        if self.mode == "serial":
            self.ser = Win32Serial(self.port, self.baud, timeout_ms=200)

    def grab_frames(self, n_frames: int = 4, timeout_s: float = 12.0, swap_lr: bool = False):
        if self.mode=="osv8":
            from osv8_source import grab
            try:
                return grab(n_frames,timeout_s,swap_lr),0
            except ValueError as exc:
                print("[REJECT] OSV8",exc)
                return [],0
        if self.mode == "serial":
            crc_before=self.parser.crc_errors
            bad_before=self.parser.invalid_headers
            self.parser.buf.clear()
            self.ser.purge_rx()
            self.parser.buf.clear()
            frames = []
            t0 = time.monotonic()
            while len(frames) < n_frames and (time.monotonic() - t0) < timeout_s:
                chunk = self.ser.read(16384)
                if chunk:
                    for fr in self.parser.feed(chunk):
                        if swap_lr:
                            fr["cam1"], fr["cam2"] = fr["cam2"], fr["cam1"]
                        frames.append(fr)
                        if len(frames) >= n_frames:
                            break
            if self.parser.invalid_headers>bad_before:return [],int(self.parser.crc_errors-crc_before)
            return frames, int(self.parser.crc_errors-crc_before)

        if self.mode == "dir":
            if not self.watch_dir or not self.watch_dir.exists():
                raise FileNotFoundError(f"高分图像监视目录不存在: {self.watch_dir}")
            # 支持两种常见命名：latest_L.png/latest_R.png（实时覆盖），或成对 L_*.png / R_*.png
            frames = []
            t0 = time.monotonic()
            seen_sig = set()
            previous_times=None
            while len(frames) < n_frames and (time.monotonic() - t0) < timeout_s:
                l_lat = self.watch_dir / "latest_L.png"
                r_lat = self.watch_dir / "latest_R.png"
                if l_lat.exists() and r_lat.exists():
                    mt = (l_lat.stat().st_mtime_ns, r_lat.stat().st_mtime_ns)
                    if mt not in seen_sig and (previous_times is None or
                            (mt[0]>previous_times[0] and mt[1]>previous_times[1])):
                        il = cv2.imread(str(l_lat), cv2.IMREAD_GRAYSCALE)
                        ir = cv2.imread(str(r_lat), cv2.IMREAD_GRAYSCALE)
                        if il is not None and ir is not None and il.shape == ir.shape:
                            if mt!=(l_lat.stat().st_mtime_ns,r_lat.stat().st_mtime_ns):continue
                            previous_times=mt
                            seen_sig.add(mt)
                            if swap_lr:
                                il, ir = ir, il
                            frames.append({
                                "frame_id": None, "width": il.shape[1], "height": il.shape[0],
                                "flags": None, "cam1_ok": None, "cam2_ok": None,
                                "ae_locked": None, "flip_hw": None, "skew_ms": None,
                                "cam1": il, "cam2": ir,
                            })
                            continue
                    # Do not mix latest and numbered files in one burst.
                    time.sleep(.01)
                    continue
                # 查找编号对 L_00.png / R_00.png ...
                l_files = sorted((p for p in self.watch_dir.glob("L_*.png") if p.stem[2:].isdigit()),
                                 key=lambda p:int(p.stem[2:]))
                for lf in l_files[-n_frames:]:
                    rf = self.watch_dir / ("R_" + lf.name[2:])
                    if rf.exists() and str(lf) not in seen_sig:
                        mt=(lf.stat().st_mtime_ns,rf.stat().st_mtime_ns)
                        il = cv2.imread(str(lf), cv2.IMREAD_GRAYSCALE)
                        ir = cv2.imread(str(rf), cv2.IMREAD_GRAYSCALE)
                        if il is not None and ir is not None and il.shape == ir.shape:
                            if mt!=(lf.stat().st_mtime_ns,rf.stat().st_mtime_ns):continue
                            seen_sig.add(str(lf))
                            if swap_lr:
                                il, ir = ir, il
                            frames.append({
                                "frame_id": None, "width": il.shape[1], "height": il.shape[0],
                                "flags": None, "cam1_ok": None, "cam2_ok": None,
                                "ae_locked": None, "flip_hw": None, "skew_ms": None,
                                "cam1": il, "cam2": ir,
                            })
                            if len(frames) >= n_frames:
                                break
                time.sleep(0.05)
            return frames, 0

        if self.mode == "synth":
            W, H = self.synth_size
            frames = []
            for k in range(n_frames):
                img_l = np.full((H, W), 110, dtype=np.uint8)
                cv2.rectangle(img_l, (W // 4, H // 4), (3 * W // 4, 3 * H // 4), 190, -1)
                img_r = np.roll(img_l, -12, axis=1)
                self._synth_idx += 1
                frames.append({
                    "frame_id": self._synth_idx, "width": W, "height": H, "flags": 0x33,
                    "cam1_ok": True, "cam2_ok": True, "ae_locked": True, "flip_hw": True,
                    "skew_ms": 0.0, "cam1": img_l, "cam2": img_r,
                })
            return frames, 0

        raise ValueError(f"Unsupported mode: {self.mode}")

    def close(self):
        if self.ser:
            self.ser.close()
            self.ser = None


def burst_metadata(frames,mode,swap_lr):
    if not frames or any(f['cam1'].shape!=frames[0]['cam1'].shape or
                         f['cam2'].shape!=frames[0]['cam1'].shape for f in frames):
        raise ValueError("frame_extent")
    ids=[f['frame_id'] for f in frames]
    if mode in ('osv8','serial'):
        wrap=2**(32 if mode=='osv8' else 16)
        if any((b-a)%wrap!=1 for a,b in zip(ids,ids[1:])):
            raise ValueError("frame_gap")
    def flag(name):
        return all(f[name] for f in frames) if all(f[name] is not None for f in frames) else None
    skew=[f['skew_ms'] for f in frames]
    return dict(source_mode=mode,source_ids=ids,swap_lr=bool(swap_lr),
                ae_locked_all=flag("ae_locked"),flip_hw_all=flag("flip_hw"),
                skew_ms_median=round(float(np.median(skew)),2) if None not in skew else None,
                app_crc_checked=mode=="serial",frame_numbers_verified=mode in ("serial","osv8"))


def write_png(path,image):
    ok,raw=cv2.imencode(".png",image)
    if not ok:raise OSError("PNG encode failed")
    with Path(path).open("xb") as f:
        f.write(raw.tobytes())
