"""Independent geometry, albedo and noise for temporal comparisons."""
import numpy as np

def render_blind_pair(
    z_center_mm: float,
    box_lwh_mm=(180.0, 120.0, 80.0),
    yaw_deg: float = 28.0,
    light_mode: str = "normal",
    fx: float = 480.0,
    baseline_mm: float = 60.0,
    w: int = 320,
    h: int = 240,
    texture_seed: int = 2026, *, sensor_noise_seed=None,
    pitch_deg=65., contrast=1., wall_fraction=0.,
):
    """零偏移 (d_off = 0) 真实双目射线追踪渲染，确保所有有效像素落入无偏置硬件搜索窗。"""
    import cv2

    cx, cy = w / 2.0, h / 2.0
    box_L, box_W, box_H = box_lwh_mm
    pitch = np.deg2rad(pitch_deg)
    up_t = np.array([0.0, -np.cos(pitch), -np.sin(pitch)])
    ex_t = np.array([1.0, 0.0, 0.0])
    ey_t = np.array([0.0, -np.sin(pitch), np.cos(pitch)])
    p0 = np.array([0.0, 0.0, float(z_center_mm)]) + (box_H * 0.20) * (-ey_t)

    yy, xx = np.mgrid[0:h, 0:w].astype(np.float64)
    th = np.deg2rad(yaw_deg)
    ct, st = np.cos(th), np.sin(th)
    R_box = np.stack([ct * ex_t + st * ey_t, -st * ex_t + ct * ey_t, up_t], axis=1)
    box_center = p0 + (box_H * 0.5) * up_t
    half = np.array([box_L * 0.5, box_W * 0.5, box_H * 0.5])

    def _trace(cam_origin):
        rx_c = (xx - cx) / fx
        ry_c = (yy - cy) / fx
        d0_c = float(np.dot(up_t, p0 - cam_origin))
        denom_c = up_t[0] * rx_c + up_t[1] * ry_c + up_t[2]
        t_tab = np.clip(d0_c / np.minimum(denom_c, -0.05), 250.0, 6000.0)
        dirs_c = np.stack([rx_c, ry_c, np.ones_like(rx_c)], axis=-1)
        o_box_c = R_box.T @ (cam_origin - box_center)
        dirs_box_c = dirs_c @ R_box
        tmin_c = np.zeros((h, w), dtype=np.float64)
        tmax_c = np.full((h, w), 1e9, dtype=np.float64)
        for k in range(3):
            dk, ok = dirs_box_c[:, :, k], o_box_c[k]
            safe_d = np.where(np.abs(dk) > 1e-8, dk, 1e-8)
            t1, t2 = (-half[k] - ok) / safe_d, (half[k] - ok) / safe_d
            tmin_c = np.maximum(tmin_c, np.minimum(t1, t2))
            tmax_c = np.minimum(tmax_c, np.maximum(t1, t2))
            tmax_c[(np.abs(dk) <= 1e-8) & ((ok < -half[k]) | (ok > half[k]))] = -1.0
        hit_c = (tmax_c >= tmin_c) & (tmin_c > 0) & (tmin_c < t_tab)
        z_c = np.where(hit_c, tmin_c, t_tab)
        P_c = cam_origin.reshape(1, 1, 3) + z_c[:, :, None] * dirs_c
        # 固定物理世界纹理尺度 (2.0 texel/mm -> 不随距离人为放大纹理!)
        tex_scale = 0.5
        rel_tab = P_c - p0.reshape(1, 1, 3)
        u_tab = (rel_tab @ ex_t) * tex_scale + 256.0
        v_tab = (rel_tab @ ey_t) * tex_scale + 256.0
        Q_box = (P_c - box_center.reshape(1, 1, 3)) @ R_box
        u_box = (Q_box[:, :, 0] + 0.65 * Q_box[:, :, 2]) * tex_scale + 256.0
        v_box = (Q_box[:, :, 1] - 0.65 * Q_box[:, :, 2]) * tex_scale + 256.0
        return z_c, hit_c, u_tab, v_tab, u_box, v_box

    z_l, hit_l, ut_l, vt_l, ub_l, vb_l = _trace(np.array([0.0, 0.0, 0.0]))
    _, hit_r, ut_r, vt_r, ub_r, vb_r = _trace(np.array([baseline_mm, 0.0, 0.0]))
    gt_disp = (fx * baseline_mm) / z_l

    # 同一场景种子 (光照仅改变传感器增益与噪声, 纹理完全一致 -> 真正配对对照!)
    rng = np.random.default_rng(texture_seed)
    tex_bg = cv2.GaussianBlur(rng.integers(35, 210, (512, 512), dtype=np.uint8), (3, 3), 0.6).astype(np.float32)
    tex_fg = cv2.GaussianBlur(rng.integers(45, 225, (512, 512), dtype=np.uint8), (3, 3), 0.6).astype(np.float32)

    tex_fg = 135 + contrast * (tex_fg - 135)

    def _samp(tex, u, v):
        return cv2.remap(tex, np.mod(u, 510.0).astype(np.float32), np.mod(v, 510.0).astype(np.float32),
                         interpolation=cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)

    left = np.where(hit_l, _samp(tex_fg, ub_l, vb_l), _samp(tex_bg, ut_l, vt_l))
    right = np.where(hit_r, _samp(tex_fg, ub_r, vb_r), _samp(tex_bg, ut_r, vt_r))

    # Finite tabletop with a separately textured background plane.
    if wall_fraction:
        wall_z = z_center_mm + 1200.
        wall = rng.integers(20, 140, (512,512), dtype=np.uint8)
        for im,hit,base in [(left,hit_l,0.),(right,hit_r,baseline_mm)]:
            outside = (yy < h*wall_fraction) & ~hit
            back = _samp(wall, (xx-cx)*wall_z/fx+base, (yy-cy)*wall_z/fx)
            im[outside] = back[outside]
            if base == 0: gt_disp[outside] = fx*baseline_mm/wall_z
    rng_n = np.random.default_rng(texture_seed + 77 if sensor_noise_seed is None else sensor_noise_seed)
    if light_mode == "bright":
        left = np.clip(left * 1.25 + 22.0 + rng_n.normal(0, 2.0, left.shape), 0, 255)
        right = np.clip(right * 1.20 + 18.0 + rng_n.normal(0, 2.0, right.shape), 0, 255)
    elif light_mode == "lowlight":
        left = np.clip(left * 0.38 + rng_n.normal(0, 3.0, left.shape), 0, 255)
        right = np.clip(right * 0.36 + rng_n.normal(0, 3.0, right.shape), 0, 255)
    else:
        left = np.clip(left + rng_n.normal(0, 1.2, left.shape), 0, 255)
        right = np.clip(right + rng_n.normal(0, 1.2, right.shape), 0, 255)
    return left.astype(np.uint8), right.astype(np.uint8), gt_disp, cx, cy


