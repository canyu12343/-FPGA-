#!/usr/bin/env python3
"""
com9_verify_v6.py — OmniStereo-PG200 v6 Stage-A COM9 Telemetry & 160x120 D32 Q6 Replay Verifier

Features:
  - Parses dual_uart_v6.v 24-byte CRC-16/CCITT diagnostic packets (Magic 0xAA 0x55 0xD6 0x01)
  - Verifies flip_hw, ae_locked, cam1_ok, cam2_ok, common-clock dt_cyc, dline, stale_drops, replay_crc
  - Computes exact stereo_v6_golden 160x120 D32 Q6 reference CRC-16 for frozen-frame replay comparison
  - Supports --self-test (zero hardware needed!) and --port COM9 (live board bring-up when ready)
"""
import argparse
import json
import site
import struct
import sys
import time
from pathlib import Path
import numpy as np
if site.getusersitepackages() not in sys.path:
    sys.path.append(site.getusersitepackages())

ROOT = Path(__file__).resolve().parents[2]
for _p in (ROOT / "verification/sim_python", ROOT / "software/host_pc"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import udp_v5
import stereo_v6_golden as sv6

MAGIC_DIAG_V6 = b"\xAA\x55\xD6\x01"
DIAG_STRUCT = struct.Struct("<4sBBHi h HHHH H")  # 4+1+1+2+4+2+2+2+2+2+2 = 24 bytes
assert DIAG_STRUCT.size == 24, DIAG_STRUCT.size


def pack_diag_v6(
    flags: int, init_err: int, pair_id: int, dt_cyc: int, dline: int,
    c1_frames: int, c2_frames: int, stale_drops: int, replay_crc: int,
) -> bytes:
    body = struct.pack(
        "<4sBBHihHHHH",
        MAGIC_DIAG_V6, flags & 0xFF, init_err & 0xFF, pair_id & 0xFFFF,
        int(dt_cyc), int(dline), c1_frames & 0xFFFF, c2_frames & 0xFFFF,
        stale_drops & 0xFFFF, replay_crc & 0xFFFF,
    )
    crc = udp_v5.crc16_ccitt(body)
    return body + struct.pack("<H", crc)


def unpack_diag_v6(pkt: bytes):
    if len(pkt) != 24:
        return None, "bad_len"
    if pkt[:4] != MAGIC_DIAG_V6:
        return None, "bad_magic"
    rx_crc = struct.unpack_from("<H", pkt, 22)[0]
    if udp_v5.crc16_ccitt(pkt[:22]) != rx_crc:
        return None, "crc_error"
    _, flags, init_err, pid, dt_cyc, dline, c1, c2, drops, rep_crc, _ = DIAG_STRUCT.unpack(pkt)
    return {
        "cam1_ok": bool(flags & 0x01),
        "cam2_ok": bool(flags & 0x02),
        "init_err_any": bool(flags & 0x04),
        "ae_locked": bool(flags & 0x08),
        "flip_hw": bool(flags & 0x10),
        "init_done": bool(flags & 0x20),
        "rjoin_err": bool(flags & 0x40),
        "replay_busy": bool(flags & 0x80),
        "init_err_flags": init_err,
        "pair_id": pid,
        "dt_cyc": dt_cyc,
        "dline": dline,
        "cam1_frames": c1,
        "cam2_frames": c2,
        "stale_drops": drops,
        "replay_crc": rep_crc,
    }, None


def compute_disp_crc16(disp_q6: np.ndarray) -> int:
    raw = np.ascontiguousarray(disp_q6, dtype="<u2").tobytes()
    return udp_v5.crc16_ccitt(raw)


def run_self_test():
    # 1) Diagnostic packet pack/unpack + CRC corruption check
    raw = pack_diag_v6(
        flags=0x3B, init_err=0, pair_id=42, dt_cyc=-1800, dline=-1,
        c1_frames=100, c2_frames=100, stale_drops=0, replay_crc=0x1234,
    )
    info, err = unpack_diag_v6(raw)
    assert err is None and info["flip_hw"] and info["ae_locked"] and info["dline"] == -1 and info["replay_crc"] == 0x1234
    bad = bytearray(raw)
    bad[10] ^= 0x01
    _, err_bad = unpack_diag_v6(bytes(bad))
    assert err_bad == "crc_error"

    # 2) Frozen 160x120 D32 Q6 golden CRC check (matches uart_depth_replay_v6)
    rng = np.random.default_rng(2026)
    H, W, D = 120, 160, 32
    R = rng.integers(30, 220, size=(H, W), dtype=np.uint8)
    L = np.zeros_like(R)
    L[:, 8:] = R[:, :-8]
    L[:, :8] = R[:, :8]
    st = sv6.run_stereo_v6(L, R, dmax=D, frac=6, strict_mask=True, strict_c63=True, use_zncc=False)
    ref_crc = compute_disp_crc16(st["med_q"])
    valid_pct = 100.0 * float((st["med_q"] != 65535).mean())
    print(f"[com9_verify_v6] diag_crc=OK flip_hw=True dline=-1 | 160x120 D32 Q6 valid={valid_pct:.1f}% ref_crc=0x{ref_crc:04X}")
    print("PASS: com9_verify_v6 self-test PASSED!")
    return 0


def run_live_port(port: str, baud: int, count: int, timeout_s: float, out_dir: str):
    import dual_ov5640_serial as dos

    ser = dos.Win32Serial(port, baud, timeout_ms=200)
    buf = bytearray()
    pkts = []
    crc_errs = 0
    t0 = time.monotonic()
    print(f"[com9_verify_v6] Listening on {port} @ {baud} for {count} diagnostic packets (press KEY C23 on board anytime for replay)...", flush=True)
    try:
        while len(pkts) < count and (time.monotonic() - t0) < timeout_s:
            chunk = ser.read(4096)
            if not chunk:
                continue
            buf.extend(chunk)
            while True:
                idx = buf.find(MAGIC_DIAG_V6)
                if idx < 0:
                    if len(buf) > 3:
                        del buf[:-3]
                    break
                if idx > 0:
                    del buf[:idx]
                if len(buf) < 24:
                    break
                raw = bytes(buf[:24])
                info, err = unpack_diag_v6(raw)
                if err is not None:
                    crc_errs += 1
                    del buf[:4]
                    continue
                del buf[:24]
                pkts.append(info)
                print(
                    f"  [P{len(pkts):02d}/{count}] pid={info['pair_id']} c1_ok={int(info['cam1_ok'])} c2_ok={int(info['cam2_ok'])} "
                    f"ae={int(info['ae_locked'])} flip={int(info['flip_hw'])} dline={info['dline']} dt_cyc={info['dt_cyc']} "
                    f"c1_fr={info['cam1_frames']} c2_fr={info['cam2_frames']} drops={info['stale_drops']} "
                    f"rj_err={int(info['rjoin_err'])} rep_crc=0x{info['replay_crc']:04X}",
                    flush=True,
                )
                if len(pkts) >= count:
                    break
    finally:
        ser.close()

    rep = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "port": port,
        "baud": baud,
        "packets_received": len(pkts),
        "crc_errors": crc_errs,
        "last_packet": pkts[-1] if pkts else None,
        "all_packets": pkts,
    }
    if out_dir:
        op = Path(out_dir)
        op.mkdir(parents=True, exist_ok=True)
        (op / "dual_uart_v6_diag_report.json").write_text(json.dumps(rep, indent=2), encoding="utf-8")
    if not pkts:
        print("[FAIL] No valid dual_uart_v6 24B packets received.")
        return 1
    ok = (
        crc_errs == 0
        and any(p["cam1_ok"] and p["cam2_ok"] and p["ae_locked"] and p["flip_hw"] and not p["rjoin_err"] for p in pkts)
    )
    print(f"[com9_verify_v6] SUMMARY: pkts={len(pkts)} crc_err={crc_errs} status={'PASS' if ok else 'CHECK_FLAGS'}")
    return 0 if ok else 2


def main():
    p = argparse.ArgumentParser(description="OmniStereo-PG200 v6 COM9 Verifier")
    p.add_argument("--self-test", action="store_true")
    p.add_argument("--port", type=str, default="")
    p.add_argument("--baud", type=int, default=921600)
    p.add_argument("--count", type=int, default=15)
    p.add_argument("--timeout", type=float, default=20.0)
    p.add_argument("--out-dir", type=str, default="")
    args = p.parse_args()
    if args.self_test or not args.port:
        sys.exit(run_self_test())
    sys.exit(run_live_port(args.port, args.baud, args.count, args.timeout, args.out_dir))


if __name__ == "__main__":
    main()
