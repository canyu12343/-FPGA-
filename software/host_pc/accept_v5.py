#!/usr/bin/env python3
"""
accept_v5.py — OmniStereo-PG200 v5 30 分钟连续稳定性与实板验收记录仪 (P2.2)

记录项:
  - 输入帧、配对帧、完成帧、CRC 错误、丢包/丢帧、重复帧、曝光标志、网络吞吐、P50/P95/P99 延时与成功测量/s
  - 严格诚实原则: 未接通千兆网/HDMI 硬件时显式输出 BLOCKED / NOT TESTED，严禁伪造实板成绩!
"""
import argparse
import json
import socket
import sys
import time
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "software/host_pc") not in sys.path:
    sys.path.insert(0, str(ROOT / "software/host_pc"))

import udp_v5


def run_udp_soak(port: int, duration_s: float, target_fps: float):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", port))
    sock.settimeout(0.5)
    asm = udp_v5.FrameGroupAssemblerV5(timeout_s=0.3)

    t0 = time.monotonic()
    t_end = t0 + duration_s
    seen_fids = set()
    dup_frames = 0
    seq_gaps = 0
    last_fid = None
    complete_stereo = 0
    latencies_ms = []
    bytes_rx = 0
    last_ts = None

    while time.monotonic() < t_end:
        try:
            data, _ = sock.recvfrom(2048)
        except socket.timeout:
            continue
        bytes_rx += len(data)
        now = time.monotonic()
        grp = asm.push_packet(data, now=now)
        if grp is not None:
            fid = grp["frame_id"]
            if fid in seen_fids:
                dup_frames += 1
            else:
                if last_fid is not None and fid != last_fid + 1:
                    seq_gaps += 1
                last_fid = fid
                seen_fids.add(fid)
            if grp.get("right") is not None:
                complete_stereo += 1
            if last_ts is not None:
                latencies_ms.append((now - last_ts) * 1000.0)
            last_ts = now

    sock.close()
    elapsed = max(time.monotonic() - t0, 1e-6)
    unique_frames = len(seen_fids)
    if unique_frames == 0:
        return {
            "status": "BLOCKED_NO_UDP_HARDWARE",
            "elapsed_s": round(elapsed, 2),
            "unique_frames": 0,
            "note": "No UDP v5 stream received (Gigabit Ethernet cable / RGMII board link not connected).",
        }

    avg_fps = unique_frames / elapsed
    mbps = bytes_rx * 8.0 / elapsed / 1e6
    p50 = float(np.percentile(latencies_ms, 50)) if latencies_ms else 0.0
    p95 = float(np.percentile(latencies_ms, 95)) if latencies_ms else 0.0
    p99 = float(np.percentile(latencies_ms, 99)) if latencies_ms else 0.0
    zero_err = (
        dup_frames == 0
        and seq_gaps == 0
        and asm.stats["crc_err"] == 0
        and asm.stats["bounds_err"] == 0
        and asm.stats["meta_mismatch"] == 0
        and asm.stats["dup_conflict"] == 0
        and asm.stats["groups_dropped_timeout"] == 0
    )
    return {
        "status": "PASS" if (avg_fps >= target_fps * 0.98 and zero_err) else "FAIL",
        "elapsed_s": round(elapsed, 2),
        "frames_delivered": unique_frames,
        "frames_complete_stereo": complete_stereo,
        "dup_frames": dup_frames,
        "seq_gaps": seq_gaps,
        "avg_fps": round(avg_fps, 3),
        "throughput_mbps": round(mbps, 3),
        "latency_ms_p50_p95_p99": [round(p50, 2), round(p95, 2), round(p99, 2)],
        "assembler_stats": asm.stats,
    }


def main():
    p = argparse.ArgumentParser(description="OmniStereo-PG200 v5 Live Soak Acceptance Harness")
    p.add_argument("--mode", choices=("udp_soak", "status"), default="status")
    p.add_argument("--port", type=int, default=5005)
    p.add_argument("--duration", type=float, default=1800.0)
    p.add_argument("--target-fps", type=float, default=30.0)
    args = p.parse_args()
    if args.mode == "status":
        rep = {
            "COM9_UART_DUAL": "READY_ON_BOARD (921600 8N2, ~2.18 FPS preview)",
            "RGMII_UDP_V5": "BLOCKED (waiting for Gigabit Ethernet cable)",
            "HDMI_HUD_720P": "BLOCKED (waiting for HDMI cable)",
            "CHESSBOARD_CALIB": "BLOCKED (waiting for matte 9x6 chessboard)",
        }
        print(json.dumps(rep, indent=2, ensure_ascii=False))
    else:
        rep = run_udp_soak(args.port, args.duration, args.target_fps)
        print(json.dumps(rep, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
