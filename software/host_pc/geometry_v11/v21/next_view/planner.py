"""V21 Next-Best-View planner with coupled pose-depth observability.

Provides the lightweight `propose(model, camera, history=None, *, config=None)`
entrypoint returning advisory-only view recommendations:
  - action="turn":       signed relative rotation `delta_deg` around up_axis
  - action="stop":       accumulated information is sufficient (diminishing gain)
  - action="reposition": rotating in place cannot satisfy stereo/observability needs
  - action="reject":     invalid input contract or non-physical candidate box
"""

from __future__ import annotations

from typing import Any, Mapping, Sequence
import numpy as np

from .contracts import (
    ROTATION_CONVENTION,
    BoxModel,
    CameraModel,
    ContractError,
    HistoryView,
    PlannerConfig,
    advisory_flags,
    parse_box_input,
    parse_config,
    parse_corners_to_box,
    validate_camera,
)
from .geometry import (
    FACE_NAMES,
    PoseSafety,
    evaluate_pose_safety,
    inspect_all_faces_from_corners,
    project_rotated_corners_batch,
    project_stereo,
    rotate_box,
    safety_flags_from_projections,
)
from .observability import (
    ObservabilitySummary,
    build_proposal_workspace,
    summarize_information,
    summarize_information_batch,
    view_effective_information_batch,
    view_effective_information_fast,
)


def _signed_yaw_between(ref_box: BoxModel, other_box: BoxModel) -> float:
    """Signed yaw angle (deg) around ref_box.up_axis from ref_box.axes[0] to other_box.axes[0]."""
    u = ref_box.up_axis
    a = ref_box.axes[0]
    b = other_box.axes[0]
    b_proj = b - float(np.dot(b, u)) * u
    norm_b = float(np.linalg.norm(b_proj))
    if norm_b < 1e-6:
        return 0.0
    b_proj = b_proj / norm_b
    cos_a = float(np.clip(np.dot(a, b_proj), -1.0, 1.0))
    sin_a = float(np.dot(u, np.cross(a, b_proj)))
    return float(np.rad2deg(np.arctan2(sin_a, cos_a)))


def _angular_separation_deg(yaw_a: float, yaw_b: float, *, near_square: bool) -> float:
    """Cuboid-aware minimum yaw separation in degrees."""
    period = 90.0 if near_square else 180.0
    diff = abs((yaw_a - yaw_b) % period)
    return float(min(diff, period - diff))


def _parse_history(
    current_box: BoxModel,
    current_quality: float,
    current_face_quality: dict[str, float],
    current_safe: bool,
    history: Sequence[HistoryView | Mapping[str, Any]] | None,
    include_current: bool,
    cfg: PlannerConfig,
) -> list[HistoryView]:
    """Convert caller-provided observable history entries into canonical HistoryView list."""
    views: list[HistoryView] = []
    if history is not None:
        for idx, item in enumerate(history):
            if isinstance(item, HistoryView):
                views.append(item)
                continue
            if not isinstance(item, Mapping):
                raise ContractError("invalid_history", f"history[{idx}] must be a dict or HistoryView")

            usable = bool(item.get("usable", True))
            q = float(np.clip(float(item.get("quality", 1.0)), 0.0, 1.0))
            if not np.isfinite(q):
                raise ContractError("invalid_history", f"history[{idx}].quality must be finite")

            fq: dict[str, float] = {}
            raw_fq = item.get("face_quality")
            if isinstance(raw_fq, Mapping):
                for k, v in raw_fq.items():
                    fv = float(v)
                    if not np.isfinite(fv):
                        raise ContractError("invalid_history", f"history[{idx}].face_quality[{k}] not finite")
                    fq[str(k)] = float(np.clip(fv, 0.0, 1.0))
            if item.get("roof_conflict"):
                fq["top_face"] = min(fq.get("top_face", 1.0), 0.20)
            if item.get("wall_conflict"):
                fq["long_wall"] = min(fq.get("long_wall", 1.0), 0.35)
                fq["narrow_wall"] = min(fq.get("narrow_wall", 1.0), 0.35)

            if "delta_from_current_deg" in item and item["delta_from_current_deg"] is not None:
                delta = float(item["delta_from_current_deg"])
                if not np.isfinite(delta):
                    raise ContractError("invalid_history", f"history[{idx}].delta_from_current_deg not finite")
                hbox = rotate_box(current_box, delta)
            elif "corners" in item and item["corners"] is not None:
                hbox = parse_corners_to_box(item["corners"], min_upright_neg_y=cfg.min_upright_neg_y)
                delta = _signed_yaw_between(current_box, hbox)
            elif "axes" in item and item["axes"] is not None:
                ax = np.asarray(item["axes"], dtype=np.float64)
                if ax.shape != (3, 3) or not np.all(np.isfinite(ax)):
                    raise ContractError("invalid_history", f"history[{idx}].axes must be finite (3, 3)")
                hbox = BoxModel(
                    bottom_center_mm=current_box.bottom_center_mm.copy(),
                    dims_mm=current_box.dims_mm.copy(),
                    axes=ax,
                )
                delta = _signed_yaw_between(current_box, hbox)
            else:
                raise ContractError(
                    "invalid_history",
                    f"history[{idx}] must provide 'delta_from_current_deg', 'corners', or 'axes'",
                )

            views.append(
                HistoryView(
                    box=hbox,
                    delta_from_current_deg=delta,
                    quality=q,
                    face_quality=fq,
                    usable=usable,
                    is_current=False,
                )
            )

    if include_current:
        views.append(
            HistoryView(
                box=current_box,
                delta_from_current_deg=0.0,
                quality=current_quality if current_safe else 0.0,
                face_quality=dict(current_face_quality),
                usable=bool(current_safe and current_quality > 0.0),
                is_current=True,
            )
        )
    return views


def _diagnose_reposition(
    box: BoxModel,
    cam: CameraModel,
    cur_safety: PoseSafety,
    cfg: PlannerConfig,
    low_observability_only: bool = False,
) -> tuple[str, str, str]:
    """Return (reposition_hint, reason_code, reason_zh) when in-place turns fail."""
    if not cur_safety.in_z_range or cur_safety.max_disp_px >= cam.disp_max:
        clipped_frame = not (cur_safety.in_left_frame and cur_safety.in_right_frame)
        if clipped_frame:
            return (
                "move_farther_and_center",
                "too_close_and_clipped",
                "当前距离过近导致视差超上限且边缘裁剪，原地旋转无法避开，建议后移并居中。",
            )
        return (
            "move_farther",
            "disparity_above_max",
            f"当前最大名义视差 {cur_safety.max_disp_px:.1f} px 超过有效上限 {cam.disp_max:.1f} px，建议将箱体适当后移。",
        )

    if cur_safety.min_disp_px <= cam.disp_min or (
        low_observability_only and cur_safety.max_disp_px < cfg.min_reposition_disp_px
    ):
        return (
            "move_closer",
            "too_far_low_disparity",
            f"当前距离过远（视差约 {cur_safety.min_disp_px:.1f}~{cur_safety.max_disp_px:.1f} px），深度与窄边可观察性严重不足，建议移近箱体。",
        )

    if not (cur_safety.in_left_frame and cur_safety.in_right_frame):
        sides: list[str] = []
        if cur_safety.left_margin_px < 0.0:
            sides.append("左边界")
        if cur_safety.right_margin_px < 0.0:
            sides.append("右边界")
        if cur_safety.top_margin_px < 0.0:
            sides.append("上边界")
        if cur_safety.bottom_margin_px < 0.0:
            sides.append("下边界")
        if (cur_safety.left_margin_px < 0.0 and cur_safety.right_margin_px < 0.0) or (
            cur_safety.top_margin_px < 0.0 and cur_safety.bottom_margin_px < 0.0
        ):
            return (
                "move_farther_and_center",
                "box_exceeds_fov",
                "箱体投影跨度超出视野范围，原地旋转均会裁剪，建议适当后移并居中。",
            )
        side_txt = "、".join(sides) if sides else "画面边界"
        return (
            "center_in_frame",
            "clipped_near_border",
            f"箱体过于靠近{side_txt}，原地旋转及容差区间内均无法避开裁剪，建议向画面中央平移。",
        )

    if low_observability_only:
        dist_m = float(np.linalg.norm(box.center_mm - cam.midpoint_mm)) / 1000.0
        if dist_m >= 1.8 or cur_safety.max_disp_px < 8.0:
            return (
                "move_closer",
                "too_far_low_observability",
                f"当前中心距约 {dist_m:.2f} m，原地任意转角均无法将窄边/深度不确定度压到可用范围，建议移近箱体。",
            )
        return (
            "adjust_elevation_or_distance",
            "low_observability_in_place",
            "原地旋转无法获得足够的双目有效面内支撑或高度/窄边约束，建议调整摆放距离或机位俯角。",
        )

    return (
        "center_in_frame",
        "no_safe_turn_in_tolerance",
        "在当前摆放位置及手转容差范围内未找到无裁剪且视差合法的转角，建议微调位置居中后再测。",
    )


def _format_turn_reason(
    before: ObservabilitySummary,
    after: ObservabilitySummary,
    delta_deg: float,
    tol_deg: float,
    recovery: bool,
) -> tuple[str, str]:
    """Generate machine-readable reason code and concise Chinese explanation."""
    gains = {
        "narrow_edge": (before.rel_std_W - after.rel_std_W) / max(1e-6, before.rel_std_W),
        "height": (before.rel_std_H - after.rel_std_H) / max(1e-6, before.rel_std_H),
        "center_distance": (before.rel_std_D - after.rel_std_D) / max(1e-6, before.rel_std_D),
        "long_edge": (before.rel_std_L - after.rel_std_L) / max(1e-6, before.rel_std_L),
    }
    zh_names = {
        "narrow_edge": "窄边",
        "height": "高度",
        "center_distance": "中心距",
        "long_edge": "长边",
    }
    sorted_gains = sorted(gains.items(), key=lambda kv: kv[1], reverse=True)
    top_keys = [k for k, g in sorted_gains[:2] if g > 0.05]
    if not top_keys:
        top_keys = list(before.limiting_factors[:2]) or ["narrow_edge"]

    dir_zh = "右端向远处转" if delta_deg > 0 else "左端向远处转"
    focus_zh = "、".join(zh_names[k] for k in top_keys)
    code = "recovery_turn_" + "_".join(top_keys) if recovery else "improve_" + "_".join(top_keys)
    prefix = "当前姿态接近裁剪边界，建议先" if recovery else "建议"
    text_zh = (
        f"{prefix}{dir_zh} {abs(delta_deg):.1f}°（容差 ±{tol_deg:.1f}°），"
        f"主要改善{focus_zh}的可观察性"
        f"（综合相对不确定度预计由 {before.composite_risk * 100:.2f}% 降至 {after.composite_risk * 100:.2f}%）。"
    )
    return code, text_zh


def _reject_response(code: str, detail: str) -> dict[str, Any]:
    out: dict[str, Any] = {
        "action": "reject",
        "delta_deg": None,
        "away": None,
        "tolerance_deg": None,
        "reposition_hint": None,
        "reason": code,
        "reason_zh": f"输入不满足契约或几何无效（{code}）：{detail}",
        "limiting_factors": [],
        "rotation_convention": ROTATION_CONVENTION,
        "observability_before": None,
        "observability_after": None,
        "relative_gain": 0.0,
        "diagnostics": {"error": detail},
    }
    out.update(advisory_flags())
    return out


class NextViewPlanner:
    """Self-contained V21 coupled-observability Next-Best-View planner."""

    def __init__(self, config: PlannerConfig | Mapping[str, Any] | None = None) -> None:
        self.config = parse_config(config)

    def propose(
        self,
        model: BoxModel | Mapping[str, Any] | np.ndarray,
        camera: CameraModel | Mapping[str, Any],
        history: Sequence[HistoryView | Mapping[str, Any]] | None = None,
        *,
        include_current: bool = True,
        current_quality: float | None = None,
        current_face_quality: Mapping[str, float] | None = None,
    ) -> dict[str, Any]:
        cfg = self.config
        try:
            cam = validate_camera(camera)
            box, model_q, model_fq = parse_box_input(model, min_upright_neg_y=cfg.min_upright_neg_y)
        except ContractError as exc:
            return _reject_response(exc.code, exc.message)

        eff_cur_q = model_q if current_quality is None else float(np.clip(current_quality, 0.0, 1.0))
        eff_cur_fq = dict(model_fq)
        if current_face_quality is not None:
            for k, v in current_face_quality.items():
                eff_cur_fq[str(k)] = float(np.clip(float(v), 0.0, 1.0))

        cur_corners = box.corners_3d()
        cur_left, cur_right, _, cur_z = project_stereo(cur_corners, cam)
        cur_safety = evaluate_pose_safety(cur_corners, cam)
        if not cur_safety.in_z_range:
            return _reject_response(
                "non_positive_depth",
                f"Candidate box has corner depth {cur_safety.min_z_mm:.1f} mm <= z_min {cam.z_min_mm:.1f} mm",
            )

        try:
            hist_views = _parse_history(
                box,
                eff_cur_q,
                eff_cur_fq,
                cur_safety.safe,
                history,
                include_current,
                cfg,
            )
        except ContractError as exc:
            return _reject_response(exc.code, exc.message)

        # Build per-propose geometric & Fisher invariants ONCE
        ws = build_proposal_workspace(box, cam, cfg)

        # Accumulate marginalized Fisher information from all usable historical views
        info_hist = np.zeros((6, 6), dtype=np.float64)
        usable_yaws: list[float] = []
        cur_faces = inspect_all_faces_from_corners(
            box, cam, cur_corners, cur_left, cur_right, cur_z, center_mm=ws.center_mm
        )
        walls_seen_good = {"long_wall": False, "narrow_wall": False}

        for hv in hist_views:
            if not hv.usable or hv.quality <= 1e-6:
                continue
            if hv.is_current:
                hv_c3, hv_l, hv_r, hv_z = cur_corners, cur_left, cur_right, cur_z
                hv_faces = cur_faces
            else:
                hv_c3 = hv.box.corners_3d()
                hv_l, hv_r, _, hv_z = project_stereo(hv_c3, cam)
                hv_faces = inspect_all_faces_from_corners(
                    hv.box, cam, hv_c3, hv_l, hv_r, hv_z, center_mm=hv.box.center_mm
                )
            info_k, _ = view_effective_information_fast(
                hv.box,
                cam,
                cfg,
                ws,
                hv_c3,
                hv_l,
                hv_r,
                hv_z,
                view_quality=hv.quality,
                face_quality=hv.face_quality,
                faces=hv_faces,
            )
            info_hist += info_k
            usable_yaws.append(hv.delta_from_current_deg)
            for wname in ("long_wall", "narrow_wall"):
                fv = hv_faces[wname]
                if fv.visible_binocular and (fv.valid_px >= 4 or fv.aperture_px >= 18.0):
                    walls_seen_good[wname] = True

        obs_before = summarize_information(info_hist, box, cam, cfg, ws=ws)
        near_square = (box.length_mm / max(1e-6, box.width_mm)) < 1.15

        # Dense safety sweep computed ONCE; safety flags for guarded/nominal cameras
        # reuse the exact same rotated & projected 8 corners.
        max_sweep = cfg.max_turn_deg + cfg.tolerance_deg
        n_half = int(np.ceil(max_sweep / cfg.path_step_deg))
        sweep_angles = np.arange(-n_half, n_half + 1, dtype=np.float64) * cfg.path_step_deg
        zero_idx = n_half
        _, _, sw_left, sw_right, sw_disp, sw_z = project_rotated_corners_batch(box, cam, sweep_angles)

        guarded_cam = CameraModel(
            fx=cam.fx,
            fy=cam.fy,
            cx=cam.cx,
            cy=cam.cy,
            baseline_mm=cam.baseline_mm,
            d_cx=cam.d_cx,
            width=cam.width,
            height=cam.height,
            disp_min=cam.disp_min + min(0.5, 0.25 * cfg.disp_slip_guard_px),
            disp_max=max(cam.disp_min + 2.0, cam.disp_max - cfg.disp_slip_guard_px),
            border_px=cam.border_px + 2.0,
            z_min_mm=cam.z_min_mm,
            win_half_x=cam.win_half_x,
            win_half_y=cam.win_half_y,
            right_x_pad=cam.right_x_pad,
        )

        pos_cands = np.arange(cfg.min_turn_deg, cfg.max_turn_deg + 1e-6, cfg.candidate_step_deg)
        cand_angles = np.concatenate((-pos_cands[::-1], pos_cands))

        # Cache per unique probe angle: key -> (ObservabilitySummary, two_walls, min_cos, min_ap, max_ap)
        probe_cache: dict[float, tuple[ObservabilitySummary, bool, float, float, float]] = {}

        def _ensure_probes_cached(angles_needed: list[float]) -> None:
            missing = [a for a in angles_needed if a not in probe_cache]
            if not missing:
                return
            ang_arr = np.array(missing, dtype=np.float64)
            rot_axes, rot_c3, rot_l, rot_r, _, rot_z = project_rotated_corners_batch(box, cam, ang_arr)
            info_eff_batch, bf = view_effective_information_batch(
                box, cam, cfg, ws, rot_axes, rot_c3, rot_l, rot_r, rot_z
            )
            summaries = summarize_information_batch(info_hist[None, :, :] + info_eff_batch, ws, cfg)
            vis_lw = bf.visible[:, 0]
            vis_nw = bf.visible[:, 1]
            two_walls_arr = vis_lw & vis_nw
            min_cos_arr = np.minimum(bf.cos_incidence[:, 0], bf.cos_incidence[:, 1])
            ap_lw_arr = np.where(vis_lw, bf.aperture_px[:, 0], 0.0)
            ap_nw_arr = np.where(vis_nw, bf.aperture_px[:, 1], 0.0)
            min_ap_arr = np.minimum(ap_lw_arr, ap_nw_arr)
            max_ap_arr = np.maximum(ap_lw_arr, ap_nw_arr)
            for i, key in enumerate(missing):
                probe_cache[key] = (
                    summaries[i],
                    bool(two_walls_arr[i]),
                    float(min_cos_arr[i]),
                    float(min_ap_arr[i]),
                    float(max_ap_arr[i]),
                )

        def _evaluate_candidates(tol: float, use_cam: CameraModel) -> tuple[list[dict[str, Any]], bool]:
            s_safe = safety_flags_from_projections(sw_left, sw_right, sw_disp, sw_z, use_cam)
            if s_safe[zero_idx]:
                reach = s_safe.copy()
                reach[: zero_idx + 1] = np.logical_and.accumulate(s_safe[zero_idx::-1])[::-1]
                reach[zero_idx:] = np.logical_and.accumulate(s_safe[zero_idx:])
                rec_mode = False
            else:
                reach = s_safe.copy()
                rec_mode = True

            rad_steps = int(np.ceil(tol / cfg.path_step_deg))
            feasible: list[tuple[float, float]] = []
            unique_needed: set[float] = set()

            for ang in cand_angles:
                ang_f = float(ang)
                center_idx = zero_idx + int(np.rint(ang_f / cfg.path_step_deg))
                lo_i = center_idx - rad_steps
                hi_i = center_idx + rad_steps
                if lo_i < 0 or hi_i >= s_safe.size:
                    continue
                if not bool(np.all(reach[lo_i : hi_i + 1])):
                    continue

                if usable_yaws:
                    min_sep = min(
                        _angular_separation_deg(ang_f, hy, near_square=near_square)
                        for hy in usable_yaws
                    )
                    if min_sep < cfg.min_separation_deg and not rec_mode:
                        continue
                else:
                    min_sep = abs(ang_f)

                feasible.append((ang_f, float(min_sep)))
                unique_needed.add(round(ang_f - tol, 3))
                unique_needed.add(round(ang_f, 3))
                unique_needed.add(round(ang_f + tol, 3))

            if not feasible:
                return [], rec_mode

            _ensure_probes_cached(sorted(unique_needed))

            results: list[dict[str, Any]] = []
            for ang_f, min_sep in feasible:
                k_lo = round(ang_f - tol, 3)
                k_mid = round(ang_f, 3)
                k_hi = round(ang_f + tol, 3)
                p_lo = probe_cache[k_lo]
                p_mid = probe_cache[k_mid]
                p_hi = probe_cache[k_hi]

                nom_summ = p_mid[0]
                worst_summ = p_lo[0]
                if p_mid[0].composite_risk > worst_summ.composite_risk:
                    worst_summ = p_mid[0]
                if p_hi[0].composite_risk > worst_summ.composite_risk:
                    worst_summ = p_hi[0]

                two_walls_visible = p_lo[1] and p_mid[1] and p_hi[1]
                min_wall_cos = min(p_lo[2], p_mid[2], p_hi[2])
                min_wall_ap = min(p_lo[3], p_mid[3], p_hi[3])
                max_wall_ap = max(p_lo[4], p_mid[4], p_hi[4])

                robust_risk = (
                    (1.0 - cfg.robust_worst_blend) * nom_summ.composite_risk
                    + cfg.robust_worst_blend * worst_summ.composite_risk
                )
                grazing_penalty = 0.0
                if not two_walls_visible or min_wall_cos < cfg.min_two_wall_cos:
                    deficit = max(0.0, cfg.min_two_wall_cos - min_wall_cos)
                    grazing_penalty = 0.008 + 0.04 * (deficit / max(1e-6, cfg.min_two_wall_cos))

                score = (
                    robust_risk
                    + grazing_penalty
                    + cfg.turn_tiebreak_weight * (abs(ang_f) / max(1.0, cfg.max_turn_deg))
                )

                results.append(
                    {
                        "delta_deg": ang_f,
                        "tolerance_deg": tol,
                        "score": float(score),
                        "robust_risk": float(robust_risk),
                        "nominal": nom_summ,
                        "worst_in_tol": worst_summ,
                        "min_sep_deg": min_sep,
                        "min_wall_aperture_px": float(min_wall_ap),
                        "max_wall_aperture_px": float(max_wall_ap),
                        "two_walls_visible": two_walls_visible,
                        "min_wall_cos": float(min_wall_cos),
                    }
                )
            results.sort(key=lambda r: r["score"])
            return results, rec_mode

        used_tol = cfg.tolerance_deg
        tight_tol = False
        evaluated, recovery_mode = _evaluate_candidates(cfg.tolerance_deg, guarded_cam)
        if not evaluated:
            evaluated, recovery_mode = _evaluate_candidates(cfg.tolerance_deg, cam)
        if not evaluated and cfg.fallback_tolerance_deg < cfg.tolerance_deg:
            used_tol = cfg.fallback_tolerance_deg
            tight_tol = True
            evaluated, recovery_mode = _evaluate_candidates(cfg.fallback_tolerance_deg, guarded_cam)
        if not evaluated and cfg.fallback_tolerance_deg < cfg.tolerance_deg:
            evaluated, recovery_mode = _evaluate_candidates(cfg.fallback_tolerance_deg, cam)

        # Compute historical angular spread
        hist_span = 0.0
        if len(usable_yaws) >= 2:
            for i in range(len(usable_yaws)):
                for j in range(i + 1, len(usable_yaws)):
                    hist_span = max(
                        hist_span,
                        _angular_separation_deg(usable_yaws[i], usable_yaws[j], near_square=near_square),
                    )

        diag_base: dict[str, Any] = {
            "usable_history_views": len(usable_yaws),
            "history_angular_span_deg": round(hist_span, 2),
            "current_safe": cur_safety.safe,
            "current_min_disp_px": round(cur_safety.min_disp_px, 2),
            "current_max_disp_px": round(cur_safety.max_disp_px, 2),
            "current_faces": {
                name: {
                    "visible": cur_faces[name].visible_binocular,
                    "aperture_px": round(cur_faces[name].aperture_px, 2),
                    "valid_px": cur_faces[name].valid_px,
                    "span": [round(cur_faces[name].span_u, 3), round(cur_faces[name].span_v, 3)],
                }
                for name in FACE_NAMES
            },
            "safe_candidate_count": len(evaluated),
            "recovery_mode": recovery_mode,
            "tight_tolerance": tight_tol,
            "near_square_footprint": near_square,
        }

        sufficient_uncertainty = (
            obs_before.rel_std_L <= cfg.target_rel_std_edge
            and obs_before.rel_std_W <= cfg.target_rel_std_edge
            and obs_before.rel_std_H <= cfg.target_rel_std_height
            and obs_before.rel_std_D <= cfg.target_rel_std_distance
        )
        has_enough_views = len(usable_yaws) >= cfg.min_views_before_stop
        has_complementary_history = (
            hist_span >= cfg.min_separation_deg
            and walls_seen_good["long_wall"]
            and walls_seen_good["narrow_wall"]
        )

        if not evaluated:
            if has_enough_views and sufficient_uncertainty and has_complementary_history:
                out = {
                    "action": "stop",
                    "delta_deg": 0.0,
                    "away": None,
                    "tolerance_deg": None,
                    "reposition_hint": None,
                    "reason": "information_sufficient",
                    "reason_zh": (
                        f"已有 {len(usable_yaws)} 个互补视角，长/宽/高/中心距的耦合相对不确定度均达标"
                        f"（最差 {obs_before.worst_rel_std * 100:.2f}%），信息已充分，建议停止继续转箱。"
                    ),
                    "limiting_factors": list(obs_before.limiting_factors),
                    "rotation_convention": ROTATION_CONVENTION,
                    "observability_before": obs_before.to_dict(),
                    "observability_after": obs_before.to_dict(),
                    "relative_gain": 0.0,
                    "diagnostics": diag_base,
                }
                out.update(advisory_flags())
                return out

            hint, rcode, rzh = _diagnose_reposition(box, cam, cur_safety, cfg, low_observability_only=False)
            out = {
                "action": "reposition",
                "delta_deg": None,
                "away": None,
                "tolerance_deg": None,
                "reposition_hint": hint,
                "reason": rcode,
                "reason_zh": rzh,
                "limiting_factors": list(obs_before.limiting_factors),
                "rotation_convention": ROTATION_CONVENTION,
                "observability_before": obs_before.to_dict(),
                "observability_after": None,
                "relative_gain": 0.0,
                "diagnostics": diag_base,
            }
            out.update(advisory_flags())
            return out

        best = evaluated[0]
        best_after: ObservabilitySummary = best["nominal"]
        best_worst: ObservabilitySummary = best["worst_in_tol"]
        rel_gain = float(
            (obs_before.composite_risk - best["robust_risk"])
            / max(1e-9, obs_before.composite_risk)
        )

        diag_base["top_candidates"] = [
            {
                "delta_deg": round(c["delta_deg"], 2),
                "robust_risk": round(c["robust_risk"], 6),
                "nominal_worst_rel_std": round(c["nominal"].worst_rel_std, 6),
                "min_wall_aperture_px": round(c["min_wall_aperture_px"], 2),
                "min_sep_deg": round(c["min_sep_deg"], 2),
            }
            for c in evaluated[:5]
        ]

        if has_enough_views and has_complementary_history:
            if sufficient_uncertainty and (
                rel_gain < cfg.min_marginal_gain or len(usable_yaws) >= cfg.max_views
            ):
                out = {
                    "action": "stop",
                    "delta_deg": 0.0,
                    "away": None,
                    "tolerance_deg": None,
                    "reposition_hint": None,
                    "reason": "information_sufficient",
                    "reason_zh": (
                        f"已有 {len(usable_yaws)} 个互补视角，长/宽/高/中心距估计耦合不确定度均低于目标阈值"
                        f"（最差 {obs_before.worst_rel_std * 100:.2f}%，继续转动边际收益仅 {max(0.0, rel_gain) * 100:.1f}%），建议停止。"
                    ),
                    "limiting_factors": list(obs_before.limiting_factors),
                    "rotation_convention": ROTATION_CONVENTION,
                    "observability_before": obs_before.to_dict(),
                    "observability_after": best_after.to_dict(),
                    "relative_gain": round(max(0.0, rel_gain), 6),
                    "diagnostics": diag_base,
                }
                out.update(advisory_flags())
                return out

            if len(usable_yaws) >= cfg.max_views and rel_gain < 0.5 * cfg.min_marginal_gain:
                out = {
                    "action": "stop",
                    "delta_deg": 0.0,
                    "away": None,
                    "tolerance_deg": None,
                    "reposition_hint": None,
                    "reason": "max_views_diminishing_return",
                    "reason_zh": (
                        f"已达建议上限 {len(usable_yaws)} 个视角且继续转角边际改善不足 "
                        f"({max(0.0, rel_gain) * 100:.1f}%)，建议停止或评估是否需换位置重拍。"
                    ),
                    "limiting_factors": list(obs_before.limiting_factors),
                    "rotation_convention": ROTATION_CONVENTION,
                    "observability_before": obs_before.to_dict(),
                    "observability_after": best_after.to_dict(),
                    "relative_gain": round(max(0.0, rel_gain), 6),
                    "diagnostics": diag_base,
                }
                out.update(advisory_flags())
                return out

        if (
            best_worst.worst_rel_std > cfg.reposition_worst_rel_std
            and (
                cur_safety.max_disp_px < cfg.min_reposition_disp_px
                or best["min_wall_aperture_px"] < cfg.min_useful_aperture_px
                or best_worst.rel_std_D > 0.04
            )
        ):
            hint, rcode, rzh = _diagnose_reposition(box, cam, cur_safety, cfg, low_observability_only=True)
            diag_base["best_in_place_turn_deg"] = round(best["delta_deg"], 2)
            out = {
                "action": "reposition",
                "delta_deg": None,
                "away": None,
                "tolerance_deg": None,
                "reposition_hint": hint,
                "reason": rcode,
                "reason_zh": rzh,
                "limiting_factors": list(best_worst.limiting_factors),
                "rotation_convention": ROTATION_CONVENTION,
                "observability_before": obs_before.to_dict(),
                "observability_after": best_after.to_dict(),
                "relative_gain": round(max(0.0, rel_gain), 6),
                "diagnostics": diag_base,
            }
            out.update(advisory_flags())
            return out

        delta_deg = float(best["delta_deg"])
        away = "right" if delta_deg > 0.0 else "left"
        reason_code, reason_zh = _format_turn_reason(
            obs_before, best_after, delta_deg, used_tol, recovery_mode
        )
        after_dict = best_after.to_dict()
        after_dict["worst_in_tolerance_risk"] = round(best_worst.composite_risk, 6)
        after_dict["worst_in_tolerance_rel_std"] = round(best_worst.worst_rel_std, 6)

        out = {
            "action": "turn",
            "delta_deg": round(delta_deg, 2),
            "away": away,
            "tolerance_deg": round(used_tol, 2),
            "reposition_hint": None,
            "reason": reason_code,
            "reason_zh": reason_zh,
            "limiting_factors": list(obs_before.limiting_factors),
            "rotation_convention": ROTATION_CONVENTION,
            "observability_before": obs_before.to_dict(),
            "observability_after": after_dict,
            "relative_gain": round(max(0.0, rel_gain), 6),
            "diagnostics": diag_base,
        }
        out.update(advisory_flags())
        return out


def propose(
    model: BoxModel | Mapping[str, Any] | np.ndarray,
    camera: CameraModel | Mapping[str, Any],
    history: Sequence[HistoryView | Mapping[str, Any]] | None = None,
    *,
    config: PlannerConfig | Mapping[str, Any] | None = None,
    include_current: bool = True,
    current_quality: float | None = None,
    current_face_quality: Mapping[str, float] | None = None,
) -> dict[str, Any]:
    """Lightweight functional entrypoint for V21 Next-Best-View advice."""
    planner = NextViewPlanner(config=config)
    return planner.propose(
        model,
        camera,
        history,
        include_current=include_current,
        current_quality=current_quality,
        current_face_quality=current_face_quality,
    )
