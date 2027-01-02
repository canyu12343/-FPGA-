"""Runnable standalone CLI demo for OmniStereo V21 next_view (short-baseline default).

Run from repository root:
    python -B -X utf8 software/host_pc/geometry_v11/v21/next_view/demo.py
"""

from __future__ import annotations

import os

# Restrict BLAS/OMP to single thread BEFORE importing numpy
for _env_key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ[_env_key] = "1"

import json
import sys
import time
from pathlib import Path
import numpy as np

_HOST_PC = Path(__file__).resolve().parents[3]
if str(_HOST_PC) not in sys.path:
    sys.path.insert(0, str(_HOST_PC))

from geometry_v11.v21.next_view import propose  # noqa: E402


def _tilted_up(pitch_deg: float) -> list[float]:
    rad = np.deg2rad(pitch_deg)
    return [0.0, float(-np.cos(rad)), float(-np.sin(rad))]


def main() -> None:
    # Default short-baseline VGA optical parameters
    cam_vga = {
        "fx": 613.25,
        "fy": 613.25,
        "cx": 320.0,
        "cy": 240.0,
        "baseline_mm": 30.185,
        "d_cx": 0.0,
        "width": 640,
        "height": 480,
    }

    examples = [
        (
            "1) 近正对宽面（窄边严重缩扁 -> 推荐转角）",
            {
                "bottom_center_mm": [0.0, 115.0, 1050.0],
                "dims_mm": [260.0, 95.0, 160.0],
                "up_axis": _tilted_up(18.0),
                "yaw_deg": 5.0,
            },
            [],
        ),
        (
            "2) 极薄侧面箱体（280x36x170 mm -> 需大幅转出窄面）",
            {
                "bottom_center_mm": [0.0, 115.0, 1000.0],
                "dims_mm": [280.0, 36.0, 170.0],
                "up_axis": _tilted_up(20.0),
                "yaw_deg": 6.0,
            },
            [],
        ),
        (
            "3) 已有两个互补高质量视角（信息充分 -> 建议停止）",
            {
                "bottom_center_mm": [0.0, 105.0, 760.0],
                "dims_mm": [240.0, 140.0, 160.0],
                "up_axis": _tilted_up(20.0),
                "yaw_deg": 55.0,
            },
            [
                {"delta_from_current_deg": -35.0, "quality": 0.95},
                {"delta_from_current_deg": -70.0, "quality": 0.95},
            ],
        ),
        (
            "4) 过远目标（3.2 m -> 建议换位置移近）",
            {
                "bottom_center_mm": [0.0, 260.0, 3200.0],
                "dims_mm": [220.0, 75.0, 140.0],
                "up_axis": _tilted_up(15.0),
                "yaw_deg": 12.0,
            },
            [],
        ),
        (
            "5) 非法契约输入（负深度 -> 拒绝）",
            {
                "bottom_center_mm": [0.0, 0.0, -50.0],
                "dims_mm": [200.0, 100.0, 120.0],
                "up_axis": _tilted_up(15.0),
                "yaw_deg": 10.0,
            },
            [],
        ),
    ]

    # Warmup call so printed latency reflects steady-state single-call cost
    propose(examples[0][1], cam_vga, [])

    print("=== OmniStereo V21 next_view 演示（短基线 B=30.185mm；仅作取景建议，不签发实测许可）===")
    for title, model, hist in examples:
        t0 = time.perf_counter()
        res = propose(model, cam_vga, hist)
        dt_ms = (time.perf_counter() - t0) * 1000.0
        summary = {
            "action": res["action"],
            "delta_deg": res["delta_deg"],
            "away": res["away"],
            "tolerance_deg": res["tolerance_deg"],
            "reposition_hint": res["reposition_hint"],
            "reason": res["reason"],
            "reason_zh": res["reason_zh"],
            "limiting_factors": res["limiting_factors"],
            "relative_gain": res["relative_gain"],
            "latency_ms": round(dt_ms, 2),
            "advisory_only": res["advisory_only"],
            "metric_authorized": res["metric_authorized"],
        }
        print(f"\n--- {title} ---")
        print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
