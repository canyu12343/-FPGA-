"""Unit, contract, locked-equivalence, and latency tests for OmniStereo V21 next_view.

Run from repository root:
    python -B -X utf8 verification/v21_verify/next_view/test_next_view.py -v
"""

from __future__ import annotations

import os

# MUST enforce single-threaded math libraries BEFORE importing numpy
for _env_key in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS", "NUMEXPR_NUM_THREADS"):
    os.environ[_env_key] = "1"

from pathlib import Path
import sys
import time
import unittest
import numpy as np

_ROOT = Path(__file__).resolve().parents[3]
_HOST_PC = _ROOT / "software" / "host_pc"
_VERIFY_DIR = Path(__file__).resolve().parent
for _p in (str(_HOST_PC), str(_VERIFY_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from geometry_v11.v21.next_view import (  # noqa: E402
    BoxModel,
    PlannerConfig,
    parse_box_input,
    parse_corners_to_box,
    project_stereo,
    propose,
    rotate_box,
    summarize_information,
    validate_camera,
    view_effective_information,
)
from geometry_v11.v21.next_view.geometry import (  # noqa: E402
    local_to_world,
    project_rotated_corners_batch,
)
from geometry_v11.v21.next_view.observability import (  # noqa: E402
    build_proposal_workspace,
    point_jacobian_3d,
    view_effective_information_batch,
)
from evaluator import (  # noqa: E402
    SyntheticScene,
    evaluate_scene_across_policies,
    get_peak_rss_mib,
    tilted_up_axis,
)


# Project short-baseline optical parameters (default)
CAM_VGA = {
    "fx": 613.25,
    "fy": 613.25,
    "cx": 320.0,
    "cy": 240.0,
    "baseline_mm": 30.185,
    "d_cx": 0.0,
    "width": 640,
    "height": 480,
}

# Analysis-only synthetic 720p short-baseline camera (NOT real HD calibration)
CAM_HD = {
    "fx": 1060.0,
    "fy": 1060.0,
    "cx": 640.0,
    "cy": 360.0,
    "baseline_mm": 30.185,
    "d_cx": 0.0,
    "width": 1280,
    "height": 720,
}


def _up(pitch_deg: float) -> list[float]:
    r = np.deg2rad(pitch_deg)
    return [0.0, float(-np.cos(r)), float(-np.sin(r))]


# Exact pre-optimization baseline outputs locked BEFORE vectorization on B=30.185mm.
# Tuple format: (name, cam, model, history, current_face_quality, expected_dict)
LOCKED_PRE_OPT_CASES = [
    (
        "vga_headon_std",
        CAM_VGA,
        dict(bottom_center_mm=[0.0, 115.0, 1050.0], dims_mm=[260.0, 95.0, 160.0], up_axis=_up(18.0), yaw_deg=5.0),
        [],
        None,
        dict(action="turn", delta_deg=65.0, tolerance_deg=5.0, reason="improve_narrow_edge_height", b_risk=0.047361, a_risk=0.008104, gain=0.828137),
    ),
    (
        "vga_oblique_std",
        CAM_VGA,
        dict(bottom_center_mm=[25.0, 110.0, 950.0], dims_mm=[240.0, 110.0, 150.0], up_axis=_up(20.0), yaw_deg=28.0),
        [],
        None,
        dict(action="turn", delta_deg=40.0, tolerance_deg=5.0, reason="improve_narrow_edge_height", b_risk=0.014863, a_risk=0.008238, gain=0.444674),
    ),
    (
        "vga_ultra_thin",
        CAM_VGA,
        dict(bottom_center_mm=[0.0, 115.0, 1000.0], dims_mm=[280.0, 36.0, 170.0], up_axis=_up(20.0), yaw_deg=6.0),
        [],
        None,
        dict(action="turn", delta_deg=65.0, tolerance_deg=5.0, reason="improve_narrow_edge_height", b_risk=0.105279, a_risk=0.015188, gain=0.850684),
    ),
    (
        "vga_near_border",
        CAM_VGA,
        dict(bottom_center_mm=[-210.0, 95.0, 920.0], dims_mm=[270.0, 95.0, 160.0], up_axis=_up(16.0), yaw_deg=-15.0),
        [],
        None,
        dict(action="turn", delta_deg=-40.0, tolerance_deg=5.0, reason="improve_narrow_edge_height", b_risk=0.019284, a_risk=0.008640, gain=0.550240),
    ),
    (
        "vga_clip_recovery",
        CAM_VGA,
        dict(bottom_center_mm=[-325.0, 95.0, 890.0], dims_mm=[270.0, 90.0, 150.0], up_axis=_up(16.0), yaw_deg=5.0),
        [],
        None,
        dict(action="turn", delta_deg=-65.0, tolerance_deg=5.0, reason="recovery_turn_height_narrow_edge", b_risk=0.468366, a_risk=0.026886, gain=0.941899),
    ),
    (
        "vga_tight_tol",
        CAM_VGA,
        dict(bottom_center_mm=[0.0, 50.0, 375.0], dims_mm=[220.0, 95.0, 120.0], up_axis=_up(14.0), yaw_deg=8.0),
        [],
        None,
        dict(action="turn", delta_deg=55.0, tolerance_deg=5.0, reason="improve_narrow_edge_height", b_risk=0.134956, a_risk=0.019390, gain=0.856174),
    ),
    (
        "vga_weak_narrow_occ",
        CAM_VGA,
        dict(bottom_center_mm=[0.0, 110.0, 1050.0], dims_mm=[240.0, 110.0, 150.0], up_axis=_up(18.0), yaw_deg=25.0),
        [],
        {"narrow_wall": 0.05, "long_wall": 1.0, "top_face": 0.8},
        dict(action="turn", delta_deg=45.0, tolerance_deg=5.0, reason="improve_narrow_edge_height", b_risk=0.028996, a_risk=0.008188, gain=0.717299),
    ),
    (
        "vga_near_square",
        CAM_VGA,
        dict(bottom_center_mm=[0.0, 115.0, 1000.0], dims_mm=[185.0, 178.0, 160.0], up_axis=_up(18.0), yaw_deg=20.0),
        [],
        None,
        dict(action="turn", delta_deg=45.0, tolerance_deg=5.0, reason="improve_narrow_edge_height", b_risk=0.018527, a_risk=0.007866, gain=0.574773),
    ),
    (
        "vga_far_turn",
        CAM_VGA,
        dict(bottom_center_mm=[0.0, 180.0, 1850.0], dims_mm=[280.0, 115.0, 180.0], up_axis=_up(16.0), yaw_deg=8.0),
        [],
        None,
        dict(action="turn", delta_deg=65.0, tolerance_deg=5.0, reason="improve_narrow_edge_height", b_risk=0.073542, a_risk=0.011535, gain=0.841190),
    ),
    (
        "vga_far_reposition",
        CAM_VGA,
        dict(bottom_center_mm=[0.0, 260.0, 3200.0], dims_mm=[220.0, 75.0, 140.0], up_axis=_up(15.0), yaw_deg=12.0),
        [],
        None,
        dict(action="reposition", delta_deg=None, tolerance_deg=None, reason="too_far_low_disparity", b_risk=0.241485, a_risk=0.055303, gain=0.769128),
    ),
    (
        "vga_close_reposition",
        CAM_VGA,
        dict(bottom_center_mm=[0.0, 40.0, 260.0], dims_mm=[240.0, 120.0, 140.0], up_axis=_up(16.0), yaw_deg=15.0),
        [],
        None,
        dict(action="reposition", delta_deg=None, tolerance_deg=None, reason="too_close_and_clipped", b_risk=0.468592, a_risk=None, gain=0.0),
    ),
    (
        "vga_border_reposition",
        CAM_VGA,
        dict(bottom_center_mm=[-460.0, 95.0, 900.0], dims_mm=[260.0, 90.0, 150.0], up_axis=_up(16.0), yaw_deg=-8.0),
        [],
        None,
        dict(action="reposition", delta_deg=None, tolerance_deg=None, reason="clipped_near_border", b_risk=0.468352, a_risk=None, gain=0.0),
    ),
    (
        "vga_hist_2nd_turn",
        CAM_VGA,
        dict(bottom_center_mm=[0.0, 115.0, 1300.0], dims_mm=[260.0, 65.0, 160.0], up_axis=_up(18.0), yaw_deg=60.0),
        [dict(delta_from_current_deg=-55.0, quality=0.8)],
        None,
        dict(action="turn", delta_deg=50.0, tolerance_deg=5.0, reason="improve_narrow_edge_center_distance", b_risk=0.013596, a_risk=0.009398, gain=0.301018),
    ),
    (
        "vga_hist_stop",
        CAM_VGA,
        dict(bottom_center_mm=[0.0, 105.0, 760.0], dims_mm=[240.0, 140.0, 160.0], up_axis=_up(20.0), yaw_deg=55.0),
        [dict(delta_from_current_deg=-35.0, quality=0.95), dict(delta_from_current_deg=-70.0, quality=0.95)],
        None,
        dict(action="stop", delta_deg=0.0, tolerance_deg=None, reason="information_sufficient", b_risk=0.007985, a_risk=0.006791, gain=0.148664),
    ),
    (
        "hd_mid_turn",
        CAM_HD,
        dict(bottom_center_mm=[20.0, 130.0, 1350.0], dims_mm=[300.0, 110.0, 180.0], up_axis=_up(20.0), yaw_deg=14.0),
        [],
        None,
        dict(action="turn", delta_deg=55.0, tolerance_deg=5.0, reason="improve_narrow_edge_height", b_risk=0.018907, a_risk=0.005895, gain=0.687195),
    ),
    (
        "vga_reject_neg_z",
        CAM_VGA,
        dict(bottom_center_mm=[0.0, 0.0, -50.0], dims_mm=[200.0, 100.0, 120.0], up_axis=_up(15.0), yaw_deg=10.0),
        [],
        None,
        dict(action="reject", delta_deg=None, tolerance_deg=None, reason="non_positive_depth", b_risk=None, a_risk=None, gain=0.0),
    ),
]


class TestContractsAndGeometry(unittest.TestCase):
    def test_rotation_sign_pushes_screen_right_away(self) -> None:
        up = tilted_up_axis(15.0)
        box = parse_corners_to_box(
            BoxModel(
                bottom_center_mm=np.array([0.0, 100.0, 1100.0]),
                dims_mm=np.array([260.0, 100.0, 150.0]),
                axes=np.vstack(([1.0, 0.0, 0.0], np.cross(up, [1.0, 0.0, 0.0]), up)),
            ).corners_3d()
        )
        c0 = box.corners_3d()
        c_pos = rotate_box(box, +25.0).corners_3d()
        c_neg = rotate_box(box, -25.0).corners_3d()

        self.assertTrue(np.allclose(rotate_box(box, +25.0).bottom_center_mm, box.bottom_center_mm))
        left0, _, _, _ = project_stereo(c0, validate_camera(CAM_VGA))
        i_right = int(np.argmax(left0[:, 0]))
        i_left = int(np.argmin(left0[:, 0]))

        self.assertGreater(c_pos[i_right, 2], c0[i_right, 2])
        self.assertLess(c_pos[i_left, 2], c0[i_left, 2])
        self.assertLess(c_neg[i_right, 2], c0[i_right, 2])
        self.assertGreater(c_neg[i_left, 2], c0[i_left, 2])

    def test_unordered_corners_parsing_ultra_thin_and_cube(self) -> None:
        up = tilted_up_axis(22.0)
        e0 = np.array([1.0, 0.0, 0.0])
        e1 = np.cross(up, e0)
        axes = np.vstack((e0, e1, up))
        rng = np.random.default_rng(42)

        for dims in ([300.0, 18.0, 170.0], [160.0, 160.0, 160.0], [220.0, 95.0, 310.0]):
            orig = BoxModel(
                bottom_center_mm=np.array([35.0, 110.0, 1200.0]),
                dims_mm=np.array(dims),
                axes=axes,
            )
            perm = orig.corners_3d()[rng.permutation(8)]
            parsed = parse_corners_to_box(perm)
            self.assertTrue(np.allclose(parsed.bottom_center_mm, orig.bottom_center_mm, atol=1e-6))
            self.assertTrue(np.allclose(parsed.dims_mm, orig.dims_mm, atol=1e-6))
            self.assertGreater(np.linalg.det(parsed.axes), 0.999)
            self.assertLess(parsed.up_axis[1], -0.35)

    def test_point_jacobian_matches_finite_differences(self) -> None:
        up = tilted_up_axis(18.0)
        e0 = np.array([0.8, 0.0, 0.6])
        e0 = e0 - np.dot(e0, up) * up
        e0 /= np.linalg.norm(e0)
        e1 = np.cross(up, e0)
        box = BoxModel(
            bottom_center_mm=np.array([20.0, 110.0, 1150.0]),
            dims_mm=np.array([240.0, 85.0, 155.0]),
            axes=np.vstack((e0, e1, up)),
        )
        xi = np.array([0.5, -0.3, 0.8])
        jt, jp = point_jacobian_3d(box, xi)
        x0 = local_to_world(box, xi)

        eps = 1e-5
        for i in range(6):
            dims_p = box.dims_mm.copy()
            bc_p = box.bottom_center_mm.copy()
            if i < 3:
                dims_p[i] += eps
            else:
                bc_p[i - 3] += eps
            bp = BoxModel(bc_p, dims_p, box.axes)
            fd = (local_to_world(bp, xi) - x0) / eps
            self.assertTrue(np.allclose(jt[:, i], fd, atol=1e-4, rtol=1e-4))

        E = box.axes.T
        for i in range(3):
            dt = np.zeros(3)
            dt[i] = eps
            bp = BoxModel(box.bottom_center_mm + E @ dt, box.dims_mm, box.axes)
            fd = (local_to_world(bp, xi) - x0) / eps
            self.assertTrue(np.allclose(jp[:, i], fd, atol=1e-4, rtol=1e-4))

        for i in range(3):
            w = np.zeros(3)
            w[i] = eps
            rho = xi * box.dims_mm
            rot_rho = rho + np.cross(w, rho)
            xp = box.bottom_center_mm + E @ rot_rho
            fd = (xp - x0) / eps
            self.assertTrue(np.allclose(jp[:, 3 + i], fd, atol=1e-4, rtol=1e-4))


class TestOptimizationEquivalenceAndLatency(unittest.TestCase):
    def test_locked_pre_optimization_outputs_match_exactly(self) -> None:
        max_risk_diff = 0.0
        max_gain_diff = 0.0
        for name, cam, model, hist, fq, exp in LOCKED_PRE_OPT_CASES:
            with self.subTest(case=name):
                res = propose(model, cam, hist, current_face_quality=fq)
                self.assertEqual(res["action"], exp["action"])
                self.assertEqual(res["delta_deg"], exp["delta_deg"])
                self.assertEqual(res["tolerance_deg"], exp["tolerance_deg"])
                self.assertEqual(res["reason"], exp["reason"])
                self.assertTrue(res["advisory_only"])
                self.assertFalse(res["metric_authorized"])

                if exp["b_risk"] is not None:
                    diff_b = abs(float(res["observability_before"]["composite_risk"]) - exp["b_risk"])
                    max_risk_diff = max(max_risk_diff, diff_b)
                    self.assertLessEqual(diff_b, 2e-6)
                if exp["a_risk"] is not None:
                    diff_a = abs(float(res["observability_after"]["composite_risk"]) - exp["a_risk"])
                    max_risk_diff = max(max_risk_diff, diff_a)
                    self.assertLessEqual(diff_a, 2e-6)
                diff_g = abs(float(res["relative_gain"]) - exp["gain"])
                max_gain_diff = max(max_gain_diff, diff_g)
                self.assertLessEqual(diff_g, 2e-6)

        self.assertLessEqual(max_risk_diff, 2e-6)
        self.assertLessEqual(max_gain_diff, 2e-6)

    def test_batched_fisher_matches_scalar_to_machine_precision(self) -> None:
        cam = validate_camera(CAM_VGA)
        cfg = PlannerConfig()
        # Test normal, ultra-thin, and near-border partially-clipped poses across 15 angles
        models = [
            dict(bottom_center_mm=[0.0, 115.0, 1050.0], dims_mm=[260.0, 95.0, 160.0], up_axis=_up(18.0), yaw_deg=5.0),
            dict(bottom_center_mm=[0.0, 115.0, 1000.0], dims_mm=[280.0, 36.0, 170.0], up_axis=_up(20.0), yaw_deg=6.0),
            dict(bottom_center_mm=[-250.0, 95.0, 910.0], dims_mm=[270.0, 95.0, 160.0], up_axis=_up(16.0), yaw_deg=-12.0),
        ]
        angles = np.linspace(-70.0, 70.0, 15)
        max_rel_err = 0.0
        max_risk_err = 0.0
        for m in models:
            box, _, _ = parse_box_input(m)
            ws = build_proposal_workspace(box, cam, cfg)
            ra, rc, rl, rr, _, rz = project_rotated_corners_batch(box, cam, angles)
            I_batch, _ = view_effective_information_batch(box, cam, cfg, ws, ra, rc, rl, rr, rz)
            for i, ang in enumerate(angles):
                rbox = rotate_box(box, float(ang))
                I_scalar, _ = view_effective_information(rbox, cam, cfg)
                denom = max(1.0, float(np.max(np.abs(I_scalar))))
                max_rel_err = max(max_rel_err, float(np.max(np.abs(I_batch[i] - I_scalar))) / denom)
                s_b = summarize_information(I_batch[i], box, cam, cfg, ws=ws)
                s_s = summarize_information(I_scalar, box, cam, cfg, ws=ws)
                max_risk_err = max(max_risk_err, abs(s_b.composite_risk - s_s.composite_risk))

        self.assertLess(max_rel_err, 1e-10)
        self.assertLess(max_risk_err, 1e-12)

    def test_first_stop_turn_latency_and_peak_memory_budget(self) -> None:
        # Warmup
        propose(LOCKED_PRE_OPT_CASES[0][2], CAM_VGA, [])
        first_stop_cases = [
            (m, fq)
            for _, cam, m, hist, fq, exp in LOCKED_PRE_OPT_CASES
            if cam is CAM_VGA and exp["action"] == "turn" and not hist
        ]
        samples_ms: list[float] = []
        for m, fq in first_stop_cases:
            for _ in range(5):
                t0 = time.perf_counter()
                res = propose(m, CAM_VGA, [], current_face_quality=fq)
                samples_ms.append((time.perf_counter() - t0) * 1000.0)
                self.assertEqual(res["action"], "turn")

        p50 = float(np.percentile(samples_ms, 50))
        self.assertLess(p50, 40.0, f"First-stop turn P50={p50:.2f}ms exceeded 40ms budget")
        peak_mib = get_peak_rss_mib()
        self.assertLess(peak_mib, 260.0, f"Peak RSS={peak_mib:.1f} MiB exceeded 260 MiB budget")


class TestObservabilityAndActions(unittest.TestCase):
    def _assert_advisory_flags(self, res: dict) -> None:
        self.assertTrue(res["advisory_only"])
        self.assertTrue(res["diagnostic_only"])
        self.assertTrue(res["simulated"])
        self.assertFalse(res["metric_authorized"])
        self.assertFalse(res["accuracy_verified"])
        self.assertFalse(res["measurement_pass"])

    def test_schur_information_psd_and_monotone(self) -> None:
        cam = validate_camera(CAM_VGA)
        cfg = PlannerConfig()
        up = tilted_up_axis(18.0)
        e0 = np.array([1.0, 0.0, 0.0])
        box0 = BoxModel(np.array([0.0, 115.0, 1050.0]), np.array([260.0, 90.0, 160.0]), np.vstack((e0, np.cross(up, e0), up)))
        box1 = rotate_box(box0, 55.0)

        info0, _ = view_effective_information(box0, cam, cfg)
        info1, _ = view_effective_information(box1, cam, cfg)
        self.assertGreaterEqual(float(np.linalg.eigvalsh(info0).min()), -1e-9)
        self.assertGreaterEqual(float(np.linalg.eigvalsh(info1).min()), -1e-9)

        s0 = summarize_information(info0, box0, cam, cfg)
        s01 = summarize_information(info0 + info1, box0, cam, cfg)
        self.assertLess(s01.rel_std_W, s0.rel_std_W * 0.5)
        self.assertLess(s01.rel_std_D, s0.rel_std_D)
        self.assertLess(s01.rel_std_V, s0.rel_std_V * 0.6)

    def test_reject_on_invalid_contracts(self) -> None:
        r1 = propose({"bottom_center_mm": [0.0, 0.0, -20.0], "dims_mm": [200.0, 100.0, 120.0]}, CAM_VGA)
        self._assert_advisory_flags(r1)
        self.assertEqual(r1["action"], "reject")

        r2 = propose({"bottom_center_mm": [0.0, 100.0, 1000.0], "dims_mm": [200.0, 100.0, 120.0]}, dict(CAM_VGA, baseline_mm=0.0))
        self._assert_advisory_flags(r2)
        self.assertEqual(r2["action"], "reject")

        r3 = propose({"bottom_center_mm": [0.0, 100.0, 1000.0], "dims_mm": [200.0, 100.0, 120.0], "up_axis": [1.0, 0.0, 0.0]}, CAM_VGA)
        self._assert_advisory_flags(r3)
        self.assertEqual(r3["action"], "reject")

        bad_corners = np.zeros((8, 3))
        bad_corners[:, 2] = 1000.0
        r4 = propose(bad_corners, CAM_VGA)
        self._assert_advisory_flags(r4)
        self.assertEqual(r4["action"], "reject")

    def test_independent_evaluator_improves_thin_side_over_baselines(self) -> None:
        # 1) Ultra-thin side under short baseline: visibility baseline rejects due to 22 px cutoff,
        # while V21 achieves 0% clipping, 100% dual-wall interior support, and much lower W error.
        scene_thin = SyntheticScene(
            name="smoke_thin_1step_short",
            category="ultra_thin",
            description="Smoke test 1-step NBV on short-baseline ultra-thin side",
            camera=CAM_VGA,
            true_dims_mm=(280.0, 38.0, 170.0),
            true_bottom_center_mm=(0.0, 115.0, 1000.0),
            pitch_deg=20.0,
            initial_yaw_deg=6.0,
            max_turns=1,
        )
        res_thin = evaluate_scene_across_policies(scene_thin, n_trials=6, base_seed=1001)
        self.assertLess(res_thin["v21_next_view"]["med_err_W_pct"], res_thin["visibility"]["med_err_W_pct"])
        self.assertEqual(res_thin["v21_next_view"]["clip_rate_pct"], 0.0)
        self.assertGreater(res_thin["v21_next_view"]["both_walls_pct"], res_thin["visibility"]["both_walls_pct"])

        # 2) Near-left-border box under short baseline: blind fixed +35 clips, while V21 stays safe.
        scene_crop = SyntheticScene(
            name="smoke_crop_short",
            category="cropping",
            description="Smoke test near-border avoidance vs blind fixed +35",
            camera=CAM_VGA,
            true_dims_mm=(270.0, 95.0, 160.0),
            true_bottom_center_mm=(-285.0, 95.0, 900.0),
            pitch_deg=16.0,
            initial_yaw_deg=-25.0,
            max_turns=1,
        )
        res_crop = evaluate_scene_across_policies(scene_crop, n_trials=4, base_seed=2001)
        self.assertEqual(res_crop["v21_next_view"]["clip_rate_pct"], 0.0)
        self.assertGreater(res_crop["fixed_35"]["clip_rate_pct"], res_crop["v21_next_view"]["clip_rate_pct"])


if __name__ == "__main__":
    unittest.main()
