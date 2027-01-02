"""Standalone self-test suite for verification/v21_verify/virtual_rig.

Run from repository root D:\\FPGA:
    python -B -X utf8 verification/v21_verify/virtual_rig/test_virtual_rig.py
"""

from __future__ import annotations

import os

# Enforce single-threaded math libraries before importing numpy / cv2
for _var in (
    "OMP_NUM_THREADS",
    "OPENBLAS_NUM_THREADS",
    "MKL_NUM_THREADS",
    "NUMEXPR_NUM_THREADS",
    "VECLIB_MAXIMUM_THREADS",
    "BLIS_NUM_THREADS",
):
    os.environ[_var] = "1"

import ctypes
import gc
import math
import sys
import time
import tracemalloc
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

import cv2
import numpy as np

cv2.setNumThreads(1)

from verification.v21_verify.virtual_rig import Q6NoiseConfig, project_points, scene


def _set_low_priority() -> None:
    if os.name == "nt":
        try:
            BELOW_NORMAL_PRIORITY_CLASS = 0x00004000
            k32 = ctypes.windll.kernel32
            k32.GetCurrentProcess.restype = ctypes.c_void_p
            k32.SetPriorityClass.argtypes = [ctypes.c_void_p, ctypes.c_ulong]
            handle = k32.GetCurrentProcess()
            k32.SetPriorityClass(handle, BELOW_NORMAL_PRIORITY_CLASS)
        except Exception:
            pass


def _peak_rss_mib() -> float | None:
    """Query true OS peak working set size in MiB on Windows."""
    if os.name != "nt":
        return None
    try:
        class PROCESS_MEMORY_COUNTERS(ctypes.Structure):
            _fields_ = [
                ("cb", ctypes.c_ulong),
                ("PageFaultCount", ctypes.c_ulong),
                ("PeakWorkingSetSize", ctypes.c_size_t),
                ("WorkingSetSize", ctypes.c_size_t),
                ("QuotaPeakPagedPoolUsage", ctypes.c_size_t),
                ("QuotaPagedPoolUsage", ctypes.c_size_t),
                ("QuotaPeakNonPagedPoolUsage", ctypes.c_size_t),
                ("QuotaNonPagedPoolUsage", ctypes.c_size_t),
                ("PagefileUsage", ctypes.c_size_t),
                ("PeakPagefileUsage", ctypes.c_size_t),
            ]

        counters = PROCESS_MEMORY_COUNTERS()
        counters.cb = ctypes.sizeof(PROCESS_MEMORY_COUNTERS)
        k32 = ctypes.windll.kernel32
        k32.GetCurrentProcess.restype = ctypes.c_void_p
        psapi = ctypes.windll.psapi
        psapi.GetProcessMemoryInfo.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_ulong]
        psapi.GetProcessMemoryInfo.restype = ctypes.c_int
        handle = k32.GetCurrentProcess()
        ok = psapi.GetProcessMemoryInfo(handle, ctypes.byref(counters), counters.cb)
        if ok:
            return counters.PeakWorkingSetSize / (1024.0 * 1024.0)
    except Exception:
        pass
    return None


def _sample_right_by_disp(right_u8: np.ndarray, disp: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    h, w = right_u8.shape
    xs = np.arange(w, dtype=np.float32)[None, :] - disp.astype(np.float32)
    ys = np.broadcast_to(np.arange(h, dtype=np.float32)[:, None], (h, w)).copy()
    in_bounds = np.isfinite(xs) & (xs >= 1.0) & (xs <= float(w - 2))
    sampled = cv2.remap(right_u8, xs, ys, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE).astype(np.float64)
    return sampled, in_bounds


def _erode_mask(mask: np.ndarray, radius: int = 3) -> np.ndarray:
    k = 2 * radius + 1
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k))
    return cv2.erode(mask.astype(np.uint8), kernel).astype(bool)


def _ncc(a: np.ndarray, b: np.ndarray) -> float:
    a0 = a.astype(np.float64) - float(a.mean())
    b0 = b.astype(np.float64) - float(b.mean())
    denom = math.sqrt(float(np.dot(a0, a0)) * float(np.dot(b0, b0)))
    return float(np.dot(a0, b0) / denom) if denom > 1e-9 else 0.0


def test_contract_and_no_truth_leak() -> None:
    obs, truth = scene(101)
    assert set(obs.keys()) == {"cam", "eyes", "q", "valid", "n", "h"}, f"Unexpected obs keys: {obs.keys()}"
    cam = obs["cam"]
    expected_cam_keys = {"fx", "fy", "cx", "cy", "d_cx", "baseline_mm", "width", "height"}
    assert set(cam.keys()) == expected_cam_keys
    assert cam["width"] == 640 and cam["height"] == 480
    assert cam["d_cx"] != 0.0

    eyes = obs["eyes"]
    assert isinstance(eyes, tuple) and len(eyes) == 2
    for img in eyes:
        assert isinstance(img, np.ndarray)
        assert img.shape == (480, 640) and img.dtype == np.uint8 and img.flags.c_contiguous

    q, valid = obs["q"], obs["valid"]
    assert q.shape == (480, 640) and q.dtype == np.uint16 and q.flags.c_contiguous
    assert valid.shape == (480, 640) and valid.dtype == np.bool_ and valid.flags.c_contiguous
    assert np.array_equal(q > 0, valid), "q == 0 must strictly match ~valid"

    n, h = obs["n"], obs["h"]
    assert n.shape == (3,) and n.dtype == np.float64
    assert abs(float(np.linalg.norm(n)) - 1.0) < 1e-12
    assert isinstance(h, float) and h > 0.0
    assert n[2] < 0.0 and n[1] < 0.0  # facing camera (up & toward camera)

    # Required truth fields
    assert truth["corners"].shape == (8, 3) and truth["corners"].dtype == np.float64
    assert len(truth["dims"]) == 3
    assert abs(truth["rig_range_mm"] - 1000.0) < 1e-9
    assert "masks" in truth and "silhouette_left" in truth["masks"]


def test_determinism_and_seed_variation() -> None:
    obs1, tr1 = scene(2025)
    obs2, tr2 = scene(2025)
    obs3, tr3 = scene(2026)

    assert np.array_equal(obs1["eyes"][0], obs2["eyes"][0])
    assert np.array_equal(obs1["eyes"][1], obs2["eyes"][1])
    assert np.array_equal(obs1["q"], obs2["q"])
    assert np.array_equal(obs1["valid"], obs2["valid"])
    assert np.array_equal(obs1["n"], obs2["n"])
    assert obs1["h"] == obs2["h"]
    assert np.array_equal(tr1["corners"], tr2["corners"])

    # Different seeds produce distinct images & noise
    assert not np.array_equal(obs1["eyes"][0], obs3["eyes"][0])
    assert not np.array_equal(obs1["q"], obs3["q"])


def test_truth_geometry_and_reprojection() -> None:
    dims = (270.0, 138.0, 180.0)
    obs, truth = scene(7, distance_mm=1150.0, yaw_deg=34.0, dims_mm=dims, q6_noise=False)
    a = truth["corners"]
    cam_t = truth["cam_true"]
    n_t, h_t = truth["n_true"], truth["h_true"]

    # Binary corner indexing (+1: bottom->top, +2: L, +4: W) matching geometry_v11/measure.py
    axes = a[[1, 2, 4]] - a[0]
    lengths = np.linalg.norm(axes, axis=1)
    expected = np.column_stack([(np.arange(8) & b) > 0 for b in (1, 2, 4)]) @ axes + a[0]
    assert np.allclose(a, expected, atol=1e-9, rtol=1e-9)
    assert np.allclose(axes @ axes.T, np.diag(lengths ** 2), atol=1e-6, rtol=1e-9)
    assert abs(lengths[0] - dims[2]) < 1e-9  # +1 = H
    assert abs(lengths[1] - dims[0]) < 1e-9  # +2 = L
    assert abs(lengths[2] - dims[1]) < 1e-9  # +4 = W

    # Bottom corners on support plane n_true·X + h_true = 0; top corners at height +H
    bot_signed = a[[0, 2, 4, 6]] @ n_t + h_t
    top_signed = a[[1, 3, 5, 7]] @ n_t + h_t
    assert np.allclose(bot_signed, 0.0, atol=1e-9)
    assert np.allclose(top_signed, dims[2], atol=1e-9)
    # +1 edge points along +n_true
    assert np.allclose(axes[0] / lengths[0], n_t, atol=1e-12)

    # Exact rig midpoint slant range
    mid = np.array([0.5 * cam_t["baseline_mm"], 0.0, 0.0])
    assert abs(float(np.linalg.norm(a.mean(axis=0) - mid)) - 1150.0) < 1e-9
    assert abs(truth["rig_range_mm"] - 1150.0) < 1e-9

    # Reproject all 8 corners and check alignment with silhouette masks in both eyes
    uv_l = project_points(a, cam_t, eye=0)
    uv_r = project_points(a, cam_t, eye=1)
    assert np.allclose(uv_l, truth["corners_uv_left"], atol=1e-12)
    assert np.allclose(uv_r, truth["corners_uv_right"], atol=1e-12)

    for uv, sil in ((uv_l, truth["masks"]["silhouette_left"]), (uv_r, truth["masks"]["silhouette_right"])):
        ys, xs = np.nonzero(sil)
        assert abs(xs.min() - uv[:, 0].min()) <= 1.5
        assert abs(xs.max() - uv[:, 0].max()) <= 1.5
        assert abs(ys.min() - uv[:, 1].min()) <= 1.5
        assert abs(ys.max() - uv[:, 1].max()) <= 1.5

    # Reproject 3D points sampled inside the top face and check exact depth & disparity in left eye
    top_p0, top_p1, top_p2 = a[1], a[3], a[5]
    ts = np.linspace(0.15, 0.85, 11)
    pts_top = np.array(
        [top_p0 + s * (top_p1 - top_p0) + w * (top_p2 - top_p0) for s in ts for w in ts],
        dtype=np.float64,
    )
    uv_top_l = project_points(pts_top, cam_t, eye=0)
    uv_top_r = project_points(pts_top, cam_t, eye=1)
    xi = np.rint(uv_top_l[:, 0]).astype(int)
    yi = np.rint(uv_top_l[:, 1]).astype(int)
    assert np.all(truth["masks"]["face_id_left"][yi, xi] == 2), "Top face points must map to face_id=2"
    # Note: integer pixel rounding shifts by <= 0.5 px; check depth within local gradient bound
    z_samp = truth["depth_left_mm"][yi, xi]
    assert np.max(np.abs(z_samp - pts_top[:, 2])) < 3.0
    # Exact stereo epipolar check: v_L == v_R and u_L - u_R == fx * B / Z + d_cx
    assert np.allclose(uv_top_l[:, 1], uv_top_r[:, 1], atol=1e-12)
    expected_d = cam_t["fx"] * cam_t["baseline_mm"] / pts_top[:, 2] + cam_t["d_cx"]
    assert np.allclose(uv_top_l[:, 0] - uv_top_r[:, 0], expected_d, atol=1e-10)


def test_covisible_face_texture_consistency() -> None:
    # 1. Band-limited noiseless optics (optical PSF prevents Nyquist aliasing on crisp barcodes)
    obs_clean, tr_clean = scene(
        33,
        material="print",
        blur_sigma_px=0.55,
        dof_strength=0.0,
        sensor_noise_std=0.0,
        q6_noise=False,
    )
    l_c, r_c = obs_clean["eyes"]
    r_warp, inb = _sample_right_by_disp(r_c, tr_clean["disp_true_px"])
    r_warp_m, inb_m = _sample_right_by_disp(r_c, tr_clean["disp_true_px"] - 0.35)
    r_warp_p, inb_p = _sample_right_by_disp(r_c, tr_clean["disp_true_px"] + 0.35)
    fid = tr_clean["masks"]["face_id_left"]
    ho = tr_clean["masks"]["half_occluded_left"]

    checked_faces = 0
    for f_info in tr_clean["visible_faces"].values():
        if not f_info["co_visible"] or f_info["pixels_left"] < 400:
            continue
        inner = _erode_mask(fid == f_info["face_id"], radius=3) & inb & inb_m & inb_p & (~ho)
        assert inner.sum() > 150
        mae = float(np.mean(np.abs(l_c[inner].astype(np.float64) - r_warp[inner])))
        mae_m = float(np.mean(np.abs(l_c[inner].astype(np.float64) - r_warp_m[inner])))
        mae_p = float(np.mean(np.abs(l_c[inner].astype(np.float64) - r_warp_p[inner])))
        corr = _ncc(l_c[inner], r_warp[inner])
        assert mae < 2.2, f"Clean co-visible face MAE too high: {mae:.2f}"
        assert corr > 0.93, f"Clean co-visible face NCC too low: {corr:.4f}"
        assert mae < mae_m and mae < mae_p, (
            f"Zero shift must minimize photometric error (0:{mae:.2f}, -0.35:{mae_m:.2f}, +0.35:{mae_p:.2f})"
        )
        checked_faces += 1
    assert checked_faces >= 3, f"Expected 3 co-visible faces at yaw=34 deg, got {checked_faces}"

    # Floor consistency
    floor_inner = _erode_mask(fid == 0, radius=4) & inb & (~ho)
    floor_mae = float(np.mean(np.abs(l_c[floor_inner].astype(np.float64) - r_warp[floor_inner])))
    floor_ncc = _ncc(l_c[floor_inner], r_warp[floor_inner])
    assert floor_mae < 2.5 and floor_ncc > 0.985

    # 2. Default realistic optics (PSF blur + sensor noise) for print vs white material
    obs_p, tr_p = scene(33, material="print")
    obs_w, tr_w = scene(33, material="white")
    l_p, r_p = obs_p["eyes"]
    l_w, r_w = obs_w["eyes"]

    for name, l_im, r_im, tr in (("print", l_p, r_p, tr_p), ("white", l_w, r_w, tr_w)):
        rw, ib = _sample_right_by_disp(r_im, tr["disp_true_px"])
        box_in = _erode_mask(tr["masks"]["visible_mask_left"], radius=4) & ib & (~tr["masks"]["half_occluded_left"])
        mae = float(np.mean(np.abs(l_im[box_in].astype(np.float64) - rw[box_in])))
        assert mae < 4.5, f"{name} realistic cross-eye MAE too high: {mae:.2f}"

    # Printed box must have markedly richer texture gradient than white box, and floor must be well textured
    gx_p = np.abs(cv2.Sobel(l_p.astype(np.float32), cv2.CV_32F, 1, 0, ksize=3))
    gx_w = np.abs(cv2.Sobel(l_w.astype(np.float32), cv2.CV_32F, 1, 0, ksize=3))
    # Erode each face individually so internal face-seam edges don't inflate white texture metric
    in_p = np.zeros_like(tr_p["masks"]["visible_mask_left"])
    in_w = np.zeros_like(tr_w["masks"]["visible_mask_left"])
    for fid_val in range(1, 7):
        in_p |= _erode_mask(tr_p["masks"]["face_id_left"] == fid_val, radius=4)
        in_w |= _erode_mask(tr_w["masks"]["face_id_left"] == fid_val, radius=4)
    assert float(gx_p[in_p].mean()) > 2.0 * float(gx_w[in_w].mean()), "Print box should have much higher texture than white box"
    floor_m = _erode_mask(tr_p["masks"]["face_id_left"] == 0, radius=4)
    assert float(gx_p[floor_m].mean()) > 8.0, "Floor must have sufficient texture"


def test_left_right_geometry_and_scale_error() -> None:
    for sc_err in (0.0, 0.08, -0.08):
        obs, truth = scene(
            55,
            distance_mm=1000.0,
            scale_error=sc_err,
            material="print",
            blur_sigma_px=0.25,
            dof_strength=0.0,
            sensor_noise_std=0.0,
            q6_noise=False,
        )
        cam_nom = obs["cam"]
        cam_true = truth["cam_true"]
        assert abs(cam_nom["baseline_mm"] - 85.0) < 1e-12
        assert abs(cam_true["baseline_mm"] - 85.0 * (1.0 + sc_err)) < 1e-12
        # Object center to TRUE rig midpoint must stay exactly distance_mm
        mid_true = np.array([0.5 * cam_true["baseline_mm"], 0.0, 0.0])
        assert abs(float(np.linalg.norm(truth["center_mm"] - mid_true)) - 1000.0) < 1e-9
        assert abs(truth["rig_range_mm"] - 1000.0) < 1e-9

        # Cross-eye warping using true disparity matches tightly; nominal disparity mismatches when scale_error != 0
        l_im, r_im = obs["eyes"]
        d_true = truth["disp_true_px"]
        z_l = truth["depth_left_mm"]
        d_nom = cam_nom["fx"] * cam_nom["baseline_mm"] / np.where(np.isfinite(z_l), z_l, 1.0) + cam_nom["d_cx"]

        rw_true, ib_t = _sample_right_by_disp(r_im, d_true)
        rw_nom, ib_n = _sample_right_by_disp(r_im, d_nom)
        box_in = _erode_mask(truth["masks"]["visible_mask_left"], radius=4) & ib_t & ib_n & (~truth["masks"]["half_occluded_left"])

        mae_true = float(np.mean(np.abs(l_im[box_in].astype(np.float64) - rw_true[box_in])))
        mae_nom = float(np.mean(np.abs(l_im[box_in].astype(np.float64) - rw_nom[box_in])))
        assert mae_true < 2.2, f"scale_error={sc_err}: true disparity MAE={mae_true:.2f}"
        if abs(sc_err) >= 0.05:
            assert mae_nom > mae_true * 3.0 + 4.0, (
                f"scale_error={sc_err}: nominal disparity should clearly mismatch (nom={mae_nom:.2f}, true={mae_true:.2f})"
            )


def test_q6_zero_noise_bias_and_switches() -> None:
    # 1. Zero-noise with zero, positive, and negative bias_px
    for bias in (0.0, 1.75, -1.25):
        obs, truth = scene(88, bias_px=bias, q6_noise=False)
        q, valid = obs["q"], obs["valid"]
        d_true = truth["disp_true_px"]
        assert np.all(valid[np.isfinite(d_true) & ((d_true + bias) > 0.1)])
        err = (q[valid].astype(np.float64) / 64.0) - (d_true[valid].astype(np.float64) + bias)
        assert float(np.max(np.abs(err))) <= (0.5 / 64.0 + 1e-5), f"Zero-noise Q6 quantization exceeded 0.5 LSB for bias={bias}"

    # 2. Positive & negative bias_px with full Q6 noise enabled
    for bias in (1.5, -1.5):
        obs, truth = scene(89, bias_px=bias, q6_noise=True)
        box_v = obs["valid"] & _erode_mask(truth["masks"]["visible_mask_left"], radius=5)
        diff = (obs["q"][box_v].astype(np.float64) / 64.0) - truth["disp_true_px"][box_v].astype(np.float64)
        med = float(np.median(diff))
        assert abs(med - bias) < 0.45, f"Expected noisy Q6 median shift ~{bias}, got {med:.3f}"
        if bias > 0:
            assert med > 1.0
        else:
            assert med < -1.0

    # 3. Independent noise component switches
    # (a) Correlated bias ONLY
    obs_cb, tr_cb = scene(
        90,
        q6_noise=False,
        q6_correlated_bias=True,
        q6_pixel_noise=False,
        q6_boundary_contamination=False,
        q6_half_occlusion=False,
        q6_random_dropout=False,
    )
    err_cb = (obs_cb["q"].astype(np.float64) / 64.0) - tr_cb["disp_true_px"].astype(np.float64)
    v_cb = obs_cb["valid"]
    assert float(v_cb.mean()) > 0.99
    assert float(np.std(err_cb[v_cb])) > 0.05
    # High spatial autocorrelation between adjacent horizontal pixels
    ac = _ncc(err_cb[:, :-1][v_cb[:, :-1] & v_cb[:, 1:]], err_cb[:, 1:][v_cb[:, :-1] & v_cb[:, 1:]])
    assert ac > 0.95, f"Correlated bias must be spatially smooth, got lag-1 corr={ac:.3f}"

    # (b) Pixel noise ONLY: white box noisier than printed box
    obs_pn_p, tr_pn_p = scene(
        91, material="print", q6_noise=False, q6_pixel_noise=True
    )
    obs_pn_w, tr_pn_w = scene(
        91, material="white", q6_noise=False, q6_pixel_noise=True
    )
    in_p = np.zeros_like(obs_pn_p["valid"])
    in_w = np.zeros_like(obs_pn_w["valid"])
    for fid_val in range(1, 7):
        in_p |= _erode_mask(tr_pn_p["masks"]["face_id_left"] == fid_val, radius=4)
        in_w |= _erode_mask(tr_pn_w["masks"]["face_id_left"] == fid_val, radius=4)
    std_p = float(np.std(obs_pn_p["q"][in_p] / 64.0 - tr_pn_p["disp_true_px"][in_p]))
    std_w = float(np.std(obs_pn_w["q"][in_w] / 64.0 - tr_pn_w["disp_true_px"][in_w]))
    assert std_w > std_p * 1.4, f"White box Q6 pixel noise ({std_w:.3f}) should exceed print ({std_p:.3f})"

    # (c) Boundary contamination ONLY
    obs_bc, tr_bc = scene(92, q6_noise=False, q6_boundary_contamination=True)
    err_bc = np.abs(obs_bc["q"].astype(np.float64) / 64.0 - tr_bc["disp_true_px"].astype(np.float64))
    deep_inner = _erode_mask(tr_bc["masks"]["visible_mask_left"], radius=6)
    assert float(np.max(err_bc[deep_inner])) <= (0.5 / 64.0 + 1e-5), "Interior should be untouched by boundary contamination"
    assert tr_bc["diagnostics"]["q6_stats"]["boundary_affected_px"] > 100
    assert float(np.max(err_bc[obs_bc["valid"]])) > 1.0, "Boundary band should exhibit clear disparity bleeding"

    # (d) Half-occlusion ONLY
    obs_ho, tr_ho = scene(93, q6_noise=False, q6_half_occlusion=True)
    ho = tr_ho["masks"]["half_occluded_left"]
    assert int(ho.sum()) > 100
    assert not np.any(obs_ho["valid"][ho]), "Half-occluded pixels must be invalidated"
    non_ho_finite = np.isfinite(tr_ho["disp_true_px"]) & (~ho)
    assert np.all(obs_ho["valid"][non_ho_finite])

    # (e) Random dropout ONLY
    obs_do, tr_do = scene(94, q6_noise=False, q6_random_dropout=True)
    assert tr_do["diagnostics"]["q6_stats"]["dropout_px"] > 200
    assert float(obs_do["valid"].mean()) < 0.995
    v_do = obs_do["valid"]
    err_do = np.abs(obs_do["q"][v_do] / 64.0 - tr_do["disp_true_px"][v_do])
    assert float(np.max(err_do)) <= (0.5 / 64.0 + 1e-5), "Remaining valid pixels under dropout-only must stay exact"


def test_support_plane_noise_control() -> None:
    obs0, tr0 = scene(120, plane_angle_noise_deg=0.0, plane_h_noise_mm=0.0)
    assert np.allclose(obs0["n"], tr0["n_true"], atol=1e-12)
    assert abs(obs0["h"] - tr0["h_true"]) < 1e-12

    ang_errs = []
    h_errs = []
    for s in range(121, 129):
        obs, tr = scene(s, plane_angle_noise_deg=0.8, plane_h_noise_mm=3.0)
        assert abs(float(np.linalg.norm(obs["n"])) - 1.0) < 1e-12
        assert float(np.dot(obs["n"], tr["n_true"])) > 0.95
        ang_errs.append(tr["diagnostics"]["plane_angle_err_deg"])
        h_errs.append(abs(tr["diagnostics"]["plane_h_err_mm"]))
    assert max(ang_errs) > 0.1 and max(ang_errs) < 6.0
    assert max(h_errs) > 0.3 and max(h_errs) < 20.0


def test_range_and_resolution_coverage() -> None:
    # 0.5 m to 3.0 m across 640x480 and 1280x720, print and white
    configs = [
        (640, 480, 500.0, "print"),
        (640, 480, 1000.0, "white"),
        (640, 480, 2000.0, "print"),
        (640, 480, 3000.0, "print"),
        (1280, 720, 500.0, "print"),
        (1280, 720, 1500.0, "white"),
        (1280, 720, 3000.0, "print"),
    ]
    for idx, (w, h, dist, mat) in enumerate(configs):
        obs, truth = scene(300 + idx, width=w, distance_mm=dist, material=mat)
        assert obs["cam"]["width"] == w and obs["cam"]["height"] == h
        assert obs["eyes"][0].shape == (h, w) and obs["q"].shape == (h, w)
        assert not truth["clipped"], f"Box clipped unexpectedly at {w}x{h}, dist={dist} mm"
        assert abs(truth["rig_range_mm"] - dist) < 1e-9
        vis_px = truth["diagnostics"]["visible_pixels_left"]
        assert vis_px > (1200 if w == 640 else 4000), f"Box too small ({vis_px} px) at {w}x{h}, dist={dist}"
        assert truth["diagnostics"]["q6_box_valid_fraction"] > 0.55
        # Verify 3 faces visible at default yaw=34 deg
        co_vis = sum(1 for f in truth["visible_faces"].values() if f["co_visible"] and f["pixels_left"] > 100)
        assert co_vis >= 3, f"Expected 3 co-visible faces at {w}x{h}, dist={dist}, got {co_vis}"


def test_counterexample_occlusion() -> None:
    for s in (401, 402, 403):
        obs, truth = scene(
            s,
            distance_mm=1000.0,
            occlusion=True,
            blur_sigma_px=0.2,
            dof_strength=0.0,
            sensor_noise_std=0.0,
        )
        m = truth["masks"]
        occ_frac = truth["diagnostics"]["occlusion_fraction"]
        assert int(m["occluder_mask_left"].sum()) > 500
        assert 0.04 < occ_frac < 0.75, f"Seed {s}: unexpected occlusion_fraction={occ_frac:.3f}"
        # Visible box mask must be a strict subset of unoccluded silhouette
        assert np.all(m["silhouette_left"][m["visible_mask_left"]])
        assert int(m["visible_mask_left"].sum()) < int(m["silhouette_left"].sum())
        assert truth["diagnostics"]["occluder_corners"] is not None
        # Occluder itself is physically consistent across left and right eyes
        l_im, r_im = obs["eyes"]
        rw, ib = _sample_right_by_disp(r_im, truth["disp_true_px"])
        occ_in = _erode_mask(m["occluder_mask_left"], radius=3) & ib & (~m["half_occluded_left"])
        if occ_in.sum() > 100:
            mae = float(np.mean(np.abs(l_im[occ_in].astype(np.float64) - rw[occ_in])))
            assert mae < 3.0, f"Occluder cross-eye MAE too high: {mae:.2f}"


def test_counterexample_truncation() -> None:
    for aim_off in ((28.0, 0.0), (-28.0, 0.0), (0.0, 22.0)):
        obs, truth = scene(501, distance_mm=900.0, aim_offset_deg=aim_off)
        assert truth["clipped"], f"Expected clipped=True for aim_offset_deg={aim_off}"
        assert abs(truth["rig_range_mm"] - 900.0) < 1e-9
        assert np.array_equal(obs["q"] > 0, obs["valid"])
        assert np.all(np.isfinite(truth["corners"]))
        # Partial box still rendered cleanly
        assert truth["diagnostics"]["visible_pixels_left"] > 100


def test_counterexample_ultra_thin_box() -> None:
    cases = [
        (640, (270.0, 138.0, 8.0)),   # ultra-thin flat box (8 mm height)
        (1280, (270.0, 138.0, 8.0)),  # same at 1280x720
        (640, (270.0, 10.0, 180.0)),  # ultra-thin vertical slab (10 mm width)
    ]
    for i, (w, dims) in enumerate(cases):
        obs, truth = scene(600 + i, width=w, distance_mm=900.0, dims_mm=dims, q6_noise=False)
        assert not truth["clipped"]
        assert truth["dims"] == dims
        assert abs(truth["rig_range_mm"] - 900.0) < 1e-9
        # Check exact corner edge lengths even for 8 mm thin box
        a = truth["corners"]
        lens = np.linalg.norm(a[[1, 2, 4]] - a[0], axis=1)
        assert abs(lens[0] - dims[2]) < 1e-9
        assert abs(lens[1] - dims[0]) < 1e-9
        assert abs(lens[2] - dims[1]) < 1e-9
        assert truth["diagnostics"]["visible_pixels_left"] > 300
        assert np.array_equal(obs["q"] > 0, obs["valid"])


def main() -> int:
    _set_low_priority()
    tracemalloc.start()
    t0 = time.perf_counter()

    tests = [
        test_contract_and_no_truth_leak,
        test_determinism_and_seed_variation,
        test_truth_geometry_and_reprojection,
        test_covisible_face_texture_consistency,
        test_left_right_geometry_and_scale_error,
        test_q6_zero_noise_bias_and_switches,
        test_support_plane_noise_control,
        test_range_and_resolution_coverage,
        test_counterexample_occlusion,
        test_counterexample_truncation,
        test_counterexample_ultra_thin_box,
    ]

    for fn in tests:
        ts = time.perf_counter()
        fn()
        gc.collect()
        dt = time.perf_counter() - ts
        print(f"[PASS] {fn.__name__:<44s} {dt:6.2f} s")

    total_s = time.perf_counter() - t0
    _, py_peak_bytes = tracemalloc.get_traced_memory()
    tracemalloc.stop()
    py_peak_mib = py_peak_bytes / (1024.0 * 1024.0)
    rss_peak_mib = _peak_rss_mib()

    print("-" * 62)
    print(f"All {len(tests)} tests passed in {total_s:.2f} s")
    print(f"Python tracemalloc peak: {py_peak_mib:.1f} MiB")
    if rss_peak_mib is not None:
        print(f"Process PeakWorkingSetSize: {rss_peak_mib:.1f} MiB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
