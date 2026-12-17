#!/usr/bin/env python3
"""
dual_ov5640_serial.py -- Pure-Python Win32 921600-baud Binary Receiver & Auto-Epipolar
Stereo Reconstructor for Pango PG2L200H `dual_ov5640_uart_top.v`.

Packet format (38,418 bytes):
  [0..3]         : 0xAA 0x55 0xD2 0x01
  [4..5]         : frame_id (uint16 LE)
  [6..7]         : width = 160 (uint16 LE)
  [8..9]         : height = 120 (uint16 LE)
  [10]           : flags = {4'b0, cam2_to, cam1_to, cam2_ok, cam1_ok}
  [11]           : skew_ms (~1.21 ms/LSB)
  [12..13]       : cam1_frames (uint16 LE)
  [14..15]       : cam2_frames (uint16 LE)
  [16..19215]    : CAM1 160x120 uint8 grayscale
  [19216..38415] : CAM2 160x120 uint8 grayscale
  [38416..38417] : CRC-16/CCITT (poly 0x1021, init 0xFFFF, uint16 LE)
"""

import ctypes
from ctypes import wintypes
import struct
import time
import cv2
import numpy as np


MAGIC = b"\xAA\x55\xD2\x01"
PKT_LEN = 38418
IMG_W = 160
IMG_H = 120
IMG_BYTES = IMG_W * IMG_H  # 19200


# Fast 256-entry CRC-16/CCITT LUT (poly 0x1021, init 0xFFFF)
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


# ---------------------------------------------------------------------------
# Pure-Python Win32 Serial Port (Zero external pyserial dependency!)
# ---------------------------------------------------------------------------
GENERIC_READ = 0x80000000
GENERIC_WRITE = 0x40000000
OPEN_EXISTING = 3
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
PURGE_RXABORT = 0x0002
PURGE_RXCLEAR = 0x0008


class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wintypes.DWORD),
        ("BaudRate", wintypes.DWORD),
        ("fFlags", wintypes.DWORD),
        ("wReserved", wintypes.WORD),
        ("XonLim", wintypes.WORD),
        ("XoffLim", wintypes.WORD),
        ("ByteSize", wintypes.BYTE),
        ("Parity", wintypes.BYTE),
        ("StopBits", wintypes.BYTE),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", wintypes.WORD),
    ]


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


_k32 = ctypes.windll.kernel32
_k32.CreateFileW.argtypes = [
    wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p,
    wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE,
]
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
_k32.ReadFile.argtypes = [
    wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD,
    ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p,
]
_k32.ReadFile.restype = wintypes.BOOL


class Win32Serial:
    def __init__(self, port: str = "COM9", baud: int = 921600, timeout_ms: int = 80):
        dev = f"\\\\.\\{port}" if not port.startswith("\\\\.\\") else port
        h = _k32.CreateFileW(dev, GENERIC_READ | GENERIC_WRITE, 0, None, OPEN_EXISTING, 0, None)
        if h == INVALID_HANDLE_VALUE or h == 0:
            err = ctypes.get_last_error()
            raise OSError(f"无法打开串口 {port} (WinError {err})，请检查是否被其他程序占用")
        self.handle = h
        _k32.SetupComm(h, 131072, 4096)
        dcb = DCB()
        dcb.DCBlength = ctypes.sizeof(DCB)
        if not _k32.GetCommState(h, ctypes.byref(dcb)):
            self.close()
            raise OSError(f"GetCommState({port}) 失败")
        dcb.BaudRate = int(baud)
        dcb.ByteSize = 8
        dcb.Parity = 0      # NOPARITY
        dcb.StopBits = 0    # ONESTOPBIT (cleanly receives 8N2 with 1 extra idle bit)
        dcb.fFlags = 0x0001  # fBinary = 1, no flow control
        if not _k32.SetCommState(h, ctypes.byref(dcb)):
            self.close()
            raise OSError(f"SetCommState({port}@{baud}) 失败")
        to = COMMTIMEOUTS(20, 0, int(timeout_ms), 0, 100)
        _k32.SetCommTimeouts(h, ctypes.byref(to))
        _k32.PurgeComm(h, PURGE_RXABORT | PURGE_RXCLEAR)

    def read(self, n: int = 8192) -> bytes:
        if not self.handle:
            return b""
        buf = ctypes.create_string_buffer(n)
        got = wintypes.DWORD(0)
        ok = _k32.ReadFile(self.handle, buf, n, ctypes.byref(got), None)
        if not ok:
            return b""
        return buf.raw[: got.value]

    def close(self):
        if self.handle:
            _k32.CloseHandle(self.handle)
            self.handle = None


# ---------------------------------------------------------------------------
# Stateful Packet Parser
# ---------------------------------------------------------------------------
class DualOV5640Parser:
    def __init__(self):
        self.buf = bytearray()
        self.crc_errors = 0
        self.packets_ok = 0

    def feed(self, chunk: bytes):
        """Feed raw bytes and yield complete CRC-verified stereo frame dicts."""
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
            calc_crc = crc16_ccitt(pkt[: PKT_LEN - 2])
            if rx_crc != calc_crc:
                self.crc_errors += 1
                # False magic or corrupted frame: skip 4 bytes and resync
                del self.buf[:4]
                continue
            del self.buf[:PKT_LEN]
            self.packets_ok += 1
            fid, w, h, flags, skew_ms, c1_fr, c2_fr = struct.unpack_from("<HHHBBHH", pkt, 4)
            cam1 = np.frombuffer(pkt, dtype=np.uint8, count=IMG_BYTES, offset=16).reshape((IMG_H, IMG_W)).copy()
            cam2 = np.frombuffer(pkt, dtype=np.uint8, count=IMG_BYTES, offset=16 + IMG_BYTES).reshape((IMG_H, IMG_W)).copy()
            frames.append({
                "frame_id": int(fid),
                "width": int(w),
                "height": int(h),
                "flags": int(flags),
                "cam1_ok": bool(flags & 1),
                "cam2_ok": bool(flags & 2),
                "cam1_timeout": bool(flags & 4),
                "cam2_timeout": bool(flags & 8),
                "ae_locked": bool(flags & 16),
                "flip_hw": bool(flags & 32),
                "skew_ms": round(skew_ms * 1.21, 1),
                "cam1_frames": int(c1_fr),
                "cam2_frames": int(c2_fr),
                "cam1": cam1,
                "cam2": cam2,
            })
        return frames


# ---------------------------------------------------------------------------
# Auto-Epipolar Alignment + Real Stereo Depth Reconstruction for Dual OV5640
# ---------------------------------------------------------------------------
class DualOV5640StereoProcessor:
    """
    Handles real-world uncalibrated dual OV5640 160x120 pairs:
      1. Auto-detects physical Left/Right camera order (CAM1 vs CAM2) & vertical offset dy
      2. Enhances low-light indoor contrast via CLAHE + illumination gain matching
      3. Computes crisp, dense, noise-free U7.4 disparity via StereoSGBM + LRC + speckle filter
         (or OmniStereo-PG200 fixed-point) + static-pixel temporal IIR smoothing!
    """

    def __init__(self):
        # Pango 200 Dual-OV5640 physical mounting is 180-deg inverted relative to desk!
        # After ROTATE_180 on both cameras: desk is at BOTTOM, text is upright,
        # and CAM1 = physical Left eye, CAM2 = physical Right eye, dy = 0 px!
        self.rotate180 = True
        self.swapped = False
        self.dy = 0
        self.calibrated = True
        self.best_ncc = 0.45
        self.prev_left_f = None
        self.prev_disp_f = None
        self.clahe = cv2.createCLAHE(clipLimit=2.2, tileGridSize=(4, 4))

    @staticmethod
    def _guided_filter(guide_01: np.ndarray, src: np.ndarray, r: int = 7, eps: float = 0.015) -> np.ndarray:
        """Fast O(N) Edge-Preserving Guided Filter (He et al.): snaps depth edges to camera edges."""
        k = (2 * r + 1, 2 * r + 1)
        mean_I = cv2.boxFilter(guide_01, cv2.CV_32F, k)
        mean_p = cv2.boxFilter(src, cv2.CV_32F, k)
        corr_I = cv2.boxFilter(guide_01 * guide_01, cv2.CV_32F, k)
        corr_Ip = cv2.boxFilter(guide_01 * src, cv2.CV_32F, k)
        var_I = np.maximum(corr_I - mean_I * mean_I, 0.0)
        cov_Ip = corr_Ip - mean_I * mean_p
        a = cov_Ip / (var_I + eps)
        b = mean_p - a * mean_I
        mean_a = cv2.boxFilter(a, cv2.CV_32F, k)
        mean_b = cv2.boxFilter(b, cv2.CV_32F, k)
        return mean_a * guide_01 + mean_b

    def reset_calibration(self):
        self.calibrated = False
        self.prev_left_f = None
        self.prev_disp_f = None

    def set_manual_align(self, swapped: bool = None, dy: int = None):
        if swapped is not None:
            self.swapped = bool(swapped)
        if dy is not None:
            self.dy = int(np.clip(dy, -20, 20))
        self.calibrated = True
        self.prev_disp_f = None

    @staticmethod
    def _estimate_swap_and_dy(c1: np.ndarray, c2: np.ndarray):
        """
        Estimate whether (Left=c1, Right=c2) or (Left=c2, Right=c1) and vertical shift dy in [-12..12]
        by maximizing Sobel-X normalized cross-correlation over positive disparities d in [3..44].
        """
        g1 = cv2.Sobel(cv2.GaussianBlur(c1, (3, 3), 0), cv2.CV_32F, 1, 0, ksize=3)
        g2 = cv2.Sobel(cv2.GaussianBlur(c2, (3, 3), 0), cv2.CV_32F, 1, 0, ksize=3)
        h, w = c1.shape
        y0, y1 = 16, h - 16
        x0, x1 = 46, w - 12

        def _best_for_order(left_g, right_g):
            tpl = left_g[y0:y1, x0:x1]
            tpl_std = float(np.std(tpl))
            if tpl_std < 1e-3:
                return -1.0, 0, 0
            tpl_n = (tpl - float(np.mean(tpl))) / tpl_std
            best_score, best_dy, best_d = -1.0, 0, 8
            for dy in range(-12, 13):
                ry0, ry1 = y0 + dy, y1 + dy
                if ry0 < 0 or ry1 > h:
                    continue
                for d in range(2, 45, 2):
                    patch = right_g[ry0:ry1, x0 - d : x1 - d]
                    ps = float(np.std(patch))
                    if ps < 1e-3:
                        continue
                    score = float(np.mean(tpl_n * ((patch - float(np.mean(patch))) / ps)))
                    if score > best_score:
                        best_score, best_dy, best_d = score, dy, d
            return best_score, best_dy, best_d

        s0, dy0, d0 = _best_for_order(g1, g2)
        s1, dy1, d1 = _best_for_order(g2, g1)
        if s1 > s0 + 0.03:
            return True, dy1, s1, d1
        return False, dy0, s0, d0

    def process(self, cam1: np.ndarray, cam2: np.ndarray, engine: str = "sgbm", flip_hw: bool = False):
        # Rotate 180 deg ONLY when hardware flip_hw is NOT enabled (prevents double 180-deg flip!)
        if self.rotate180 and not flip_hw:
            cam1 = cv2.rotate(cam1, cv2.ROTATE_180)
            cam2 = cv2.rotate(cam2, cv2.ROTATE_180)

        # Only update swap/dy during explicit auto-calibration when strong textured NCC >= 0.25 is found
        if not self.calibrated:
            sw, dy, ncc, _ = self._estimate_swap_and_dy(cam1, cam2)
            self.best_ncc = ncc
            if ncc >= 0.25:
                self.swapped = sw
                self.dy = dy
                self.calibrated = True

        left_raw = cam2 if self.swapped else cam1
        right_raw = cam1 if self.swapped else cam2

        # Vertical alignment shift on right image
        if self.dy != 0:
            M = np.float32([[1, 0, 0], [0, 1, -self.dy]])
            right_al = cv2.warpAffine(right_raw, M, (IMG_W, IMG_H), flags=cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        else:
            right_al = right_raw

        # Match Right eye brightness/contrast to Left eye (compensate independent OV5640 AE!)
        lm, ls = float(np.mean(left_raw)), max(8.0, float(np.std(left_raw)))
        rm, rs = float(np.mean(right_al)), max(8.0, float(np.std(right_al)))
        right_gain = np.clip((right_al.astype(np.float32) - rm) * (ls / rs) + lm, 0, 255).astype(np.uint8)

        # Gentle CLAHE for crisp stereo edges even on dark boxes
        left_enh = self.clahe.apply(left_raw)
        right_enh = self.clahe.apply(right_gain)

        # Upscale 2x to 320x240 with Lanczos/Cubic so stereo subpixel & 3D cloud are rich & crisp
        W_OUT, H_OUT = 320, 240
        l_up = cv2.resize(left_enh, (W_OUT, H_OUT), interpolation=cv2.INTER_CUBIC)
        r_up = cv2.resize(right_enh, (W_OUT, H_OUT), interpolation=cv2.INTER_CUBIC)

        if engine == "omnistereo":
            from stereo_golden import omnistereo_pg200_fixed
            _, _, fill_q4, _, _ = omnistereo_pg200_fixed(
                left_enh, right_enh, dmax=48, lrc_thresh=1, uniq_margin=4
            )
            valid_lo = (fill_q4 != 0xFFFF) & (fill_q4 > 16)
            d_lo = np.where(valid_lo, fill_q4.astype(np.float32) / 16.0, 0.0)
            d_f = cv2.resize(d_lo, (W_OUT, H_OUT), interpolation=cv2.INTER_LINEAR) * 2.0
            v_up = cv2.resize(valid_lo.astype(np.uint8), (W_OUT, H_OUT), interpolation=cv2.INTER_NEAREST) > 0
            d_f = np.where(v_up & (d_f > 2.0), d_f, 0.0).astype(np.float32)
        else:
            # 320x240 StereoSGBM (numDisparities=64 covers Z=180mm..3800mm, keeps 80% horizontal FOV!)
            # Larger 7x7 window + gentle uniquenessRatio=5 captures low-texture dark surfaces (e.g. black DS100 box!)
            num_disp = 64
            bs = 7
            matcher_l = cv2.StereoSGBM_create(
                minDisparity=2,
                numDisparities=num_disp,
                blockSize=bs,
                P1=8 * bs * bs,
                P2=36 * bs * bs,
                disp12MaxDiff=3,
                uniquenessRatio=5,
                speckleWindowSize=90,
                speckleRange=3,
                preFilterCap=31,
                mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
            )
            dl_q4 = matcher_l.compute(l_up, r_up).astype(np.float32) / 16.0

            # Right-to-Left consistency check (tolerance 2.5px for real uncalibrated lenses)
            matcher_r = cv2.StereoSGBM_create(
                minDisparity=-(num_disp + 2),
                numDisparities=num_disp,
                blockSize=bs,
                P1=8 * bs * bs,
                P2=36 * bs * bs,
                disp12MaxDiff=3,
                uniquenessRatio=5,
                speckleWindowSize=90,
                speckleRange=3,
                preFilterCap=31,
                mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY,
            )
            dr_q4 = -matcher_r.compute(r_up, l_up).astype(np.float32) / 16.0

            yy, xx = np.mgrid[0:H_OUT, 0:W_OUT]
            rx = np.clip(np.rint(xx - dl_q4).astype(np.int32), 0, W_OUT - 1)
            dr_sampled = dr_q4[yy, rx]
            lrc_ok = (dl_q4 >= 3.0) & (dl_q4 < num_disp - 1) & (np.abs(dl_q4 - dr_sampled) <= 2.5)

            d_f = np.where(lrc_ok, dl_q4, 0.0).astype(np.float32)
            d_med = cv2.medianBlur(d_f, 5)
            d_f = np.where(d_med >= 3.0, d_med, d_f).astype(np.float32)

            # Isotropic multi-scale normalized Gaussian fill + Edge-Aware Guided Filter (ZERO horizontal banding!)
            fov_x0 = num_disp - 4
            valid = d_f >= 3.0
            if np.count_nonzero(valid[:, fov_x0:]) > 400:
                d_sub = d_f[:, fov_x0:].copy()
                w_sub = valid[:, fov_x0:].astype(np.float32)
                g_sub = l_up[:, fov_x0:].astype(np.float32) / 255.0

                # Tight isotropic fill (ksize=7, 13 only) so foreground cup/box depth NEVER smears into dark walls!
                filled = d_sub.copy()
                w_cur = w_sub.copy()
                for ksize in (7, 13):
                    num = cv2.GaussianBlur(filled * w_cur, (ksize, ksize), 0)
                    den = cv2.GaussianBlur(w_cur, (ksize, ksize), 0)
                    ok_fill = (w_cur < 0.5) & (den > 0.14)
                    filled = np.where(ok_fill, num / np.maximum(den, 1e-4), filled)
                    w_cur = np.where(ok_fill, 1.0, w_cur)

                # Edge-aware Guided Filter snaps depth discontinuities strictly to camera edges!
                refined = self._guided_filter(g_sub, filled, r=5, eps=0.010)
                # Keep pixels where real local stereo support existed (no hallucinated depth on pitch-black walls!)
                d_f[:, fov_x0:] = np.where((w_cur > 0.5) & (refined >= 3.0), refined, 0.0)

        # Static-pixel temporal IIR smoothing: smooths static 3D point cloud while keeping moving objects crisp!
        cur_lf = l_up.astype(np.float32)
        if self.prev_left_f is not None and self.prev_disp_f is not None and self.prev_disp_f.shape == d_f.shape:
            diff_l = np.abs(cur_lf - self.prev_left_f)
            static_m = (diff_l < 20.0) & (d_f > 0) & (self.prev_disp_f > 0)
            d_f = np.where(static_m, 0.65 * self.prev_disp_f + 0.35 * d_f, d_f)
            # Fill isolated flicker holes only where scene is completely static
            fill_m = (diff_l < 12.0) & (d_f <= 0) & (self.prev_disp_f > 0)
            d_f = np.where(fill_m, self.prev_disp_f, d_f)
        self.prev_left_f = cur_lf
        self.prev_disp_f = d_f.copy()

        # Pack into U7.4 (INVALID = 0xFFFF)
        dq4 = np.where(d_f >= 3.0, np.clip(np.rint(d_f * 16.0), 48, 2047), 0xFFFF).astype(np.uint16)

        # Left display BGR (crisp contrast-stretched grayscale -> BGR)
        left_bgr = cv2.cvtColor(l_up, cv2.COLOR_GRAY2BGR)
        # Side-by-side diagnostic pair (Left | Right aligned with green epipolar guide lines!)
        pair_bgr = np.hstack([cv2.cvtColor(left_enh, cv2.COLOR_GRAY2BGR), cv2.cvtColor(right_enh, cv2.COLOR_GRAY2BGR)])
        for gy in range(20, IMG_H, 20):
            cv2.line(pair_bgr, (0, gy), (IMG_W * 2 - 1, gy), (0, 220, 120), 1)
        cv2.putText(pair_bgr, "L(CAM2)" if self.swapped else "L(CAM1)", (4, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 255), 1)
        cv2.putText(pair_bgr, f"R(dy={self.dy:+d})", (IMG_W + 4, 13), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 100, 255), 1)

        return {
            "left_bgr": left_bgr,
            "dq4": dq4,
            "pair_bgr": pair_bgr,
            "swapped": self.swapped,
            "dy": self.dy,
            "ncc": round(self.best_ncc, 3),
            "fx": 293.0,          # Verified on real 400mm cup test (d=22.0px -> f*B=8790)
            "fy": 293.0,
            "cx": 160.0,
            "cy": 120.0,
            "baseline_mm": 30.0,  # Pango official Dual-OV5640 physical baseline (30.0 mm)
        }
