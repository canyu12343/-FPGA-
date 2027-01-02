"""Deterministic procedural albedo textures for floor, boxes, and occluders.

All textures are single-channel float32 reflectance maps in [0.05, 0.96] sampled
in physical 3D surface coordinates so left and right eyes observe the exact
same underlying surface pattern.
"""

from __future__ import annotations

import cv2
import numpy as np


def _multi_scale_noise(
    rng: np.random.Generator,
    height: int,
    width: int,
    scales: tuple[tuple[int, float], ...],
    periodic: bool = False,
) -> np.ndarray:
    """Synthesize band-limited multi-scale 2D noise in float32."""
    acc = np.zeros((height, width), dtype=np.float32)
    for grid, weight in scales:
        gh = max(2, int(round(height / grid)))
        gw = max(2, int(round(width / grid)))
        coarse = rng.standard_normal((gh, gw)).astype(np.float32)
        if periodic:
            # Pad 1 pixel wraparound before resizing to preserve seamless tiling
            padded = np.pad(coarse, ((0, 1), (0, 1)), mode="wrap")
            up = cv2.resize(padded, (width + 1, height + 1), interpolation=cv2.INTER_CUBIC)[:height, :width]
        else:
            up = cv2.resize(coarse, (width, height), interpolation=cv2.INTER_CUBIC)
        acc += float(weight) * up
    return acc


def make_floor_texture(rng: np.random.Generator, size: int = 512) -> np.ndarray:
    """Seamless, rich multi-scale workbench/floor albedo texture (tile = 400 mm)."""
    base = float(rng.uniform(0.36, 0.48))
    # Wood-plank / concrete workbench feel: subtle plank seams + rich multi-scale grain
    noise = _multi_scale_noise(
        rng,
        size,
        size,
        scales=((64, 0.055), (24, 0.048), (10, 0.042), (4, 0.032)),
        periodic=True,
    )
    # Directional subtle grain + fine speckles so stereo matching always has rich contrast
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32)
    phase1 = float(rng.uniform(0.0, 2.0 * np.pi))
    phase2 = float(rng.uniform(0.0, 2.0 * np.pi))
    grain = (
        0.028 * np.sin(2.0 * np.pi * (yy / (size / 6.0)) + 2.5 * noise + phase1)
        + 0.018 * np.cos(2.0 * np.pi * (xx / (size / 4.0)) - 1.5 * noise + phase2)
    )
    tex = base + noise + grain

    # Add subtle tile/plank joint lines (seamless)
    n_planks = 4
    step = size // n_planks
    for i in range(n_planks):
        y0 = i * step
        tex[y0 : y0 + 2, :] -= 0.09
        tex[(y0 + 2) % size : (y0 + 3) % size, :] += 0.03
        # Staggered cross joint
        x_joint = (i * (size // 3) + int(rng.integers(20, size - 20))) % size
        tex[y0 : y0 + step, x_joint : min(size, x_joint + 2)] -= 0.07

    # High-frequency pebble/speckle features (gentle band-limit to avoid severe aliasing)
    n_dots = 450
    xs = rng.integers(0, size, size=n_dots)
    ys = rng.integers(0, size, size=n_dots)
    radii = rng.integers(1, 4, size=n_dots)
    deltas = rng.uniform(-0.11, 0.11, size=n_dots)
    speck = np.zeros((size, size), dtype=np.float32)
    for x, y, r, dv in zip(xs, ys, radii, deltas):
        cv2.circle(speck, (int(x), int(y)), int(r), float(dv), -1, lineType=cv2.LINE_AA)
    tex += speck
    pad = 5
    padded = np.pad(tex, ((pad, pad), (pad, pad)), mode="wrap")
    tex = cv2.GaussianBlur(padded, (0, 0), sigmaX=1.0)[pad:-pad, pad:-pad]
    return np.clip(tex, 0.10, 0.85).astype(np.float32)


def _draw_barcode(canvas: np.ndarray, x0: int, y0: int, w: int, h: int, rng: np.random.Generator) -> None:
    cv2.rectangle(canvas, (x0 - 4, y0 - 4), (x0 + w + 4, y0 + h + 4), 0.86, -1)
    x = x0
    while x < x0 + w - 4:
        bar_w = int(rng.integers(4, 9))
        gap_w = int(rng.integers(4, 8))
        if x + bar_w <= x0 + w:
            canvas[y0 : y0 + h, x : x + bar_w] = 0.12
        x += bar_w + gap_w


def _make_print_face(rng: np.random.Generator, face_name: str, h_px: int, w_px: int) -> np.ndarray:
    """Create a realistic printed corrugated shipping-box face albedo texture."""
    # Kraft cardboard base albedo
    base = float(rng.uniform(0.54, 0.64))
    grain = _multi_scale_noise(
        rng,
        h_px,
        w_px,
        scales=((48, 0.032), (16, 0.024), (6, 0.018), (3, 0.012)),
        periodic=False,
    )
    # Subtle corrugated fluting lines
    yy = np.linspace(0.0, 1.0, h_px, dtype=np.float32)[:, None]
    flute = 0.010 * np.sin(2.0 * np.pi * 22.0 * yy)
    tex = np.clip(base + grain + flute, 0.15, 0.88).astype(np.float32)

    ink = float(rng.uniform(0.11, 0.19))
    border_pad = max(10, min(h_px, w_px) // 16)

    if face_name == "top":
        # Central packing tape strip + flap seam + bold parcel stencil
        seam_y = h_px // 2
        tape_half = max(14, h_px // 9)
        tex[max(0, seam_y - tape_half) : min(h_px, seam_y + tape_half), :] *= 0.90
        tex[max(0, seam_y - tape_half) : min(h_px, seam_y + tape_half), :] += 0.06
        cv2.line(tex, (0, seam_y), (w_px - 1, seam_y), ink + 0.06, 2, cv2.LINE_AA)
        # Shipping label in one quadrant
        lx0 = border_pad + w_px // 10
        ly0 = border_pad
        lw = max(60, int(w_px * 0.36))
        lh = max(36, int(h_px * 0.28))
        cv2.rectangle(tex, (lx0, ly0), (lx0 + lw, ly0 + lh), 0.87, -1)
        cv2.rectangle(tex, (lx0, ly0), (lx0 + lw, ly0 + lh), ink, 2)
        _draw_barcode(tex, lx0 + 10, ly0 + lh // 2, max(24, lw - 20), max(12, lh // 2 - 8), rng)
        code = f"OS-{int(rng.integers(100, 999))}"
        cv2.putText(
            tex,
            code,
            (lx0 + 10, ly0 + max(18, lh // 3)),
            cv2.FONT_HERSHEY_SIMPLEX,
            max(0.45, min(h_px, w_px) / 380.0),
            ink,
            2,
            cv2.LINE_AA,
        )
        # Bold directional arrow + parcel marks on lower half
        ay = min(h_px - border_pad - 20, seam_y + tape_half + max(24, h_px // 6))
        cv2.rectangle(tex, (border_pad, ay - 18), (border_pad + int(w_px * 0.42), ay + 24), ink, 2)
        cv2.putText(
            tex,
            "THIS SIDE UP",
            (border_pad + 8, ay + 10),
            cv2.FONT_HERSHEY_SIMPLEX,
            max(0.42, min(h_px, w_px) / 420.0),
            ink,
            2,
            cv2.LINE_AA,
        )
    else:
        # Outer printed graphic border
        cv2.rectangle(
            tex,
            (border_pad, border_pad),
            (w_px - border_pad, h_px - border_pad),
            ink,
            2,
        )
        # Corner alignment ticks / geometric blocks
        box_sz = max(14, min(h_px, w_px) // 8)
        cv2.rectangle(
            tex,
            (border_pad + 8, border_pad + 8),
            (border_pad + 8 + box_sz, border_pad + 8 + box_sz),
            ink,
            -1,
        )
        # Prominent printed banner text
        font_scale = max(0.55, min(h_px, w_px) / 260.0)
        label_texts = ("OMNISTEREO", "METRIC-BOX", "FRAGILE", "OPTIC LAB")
        label = label_texts[int(rng.integers(0, len(label_texts)))]
        cv2.putText(
            tex,
            label,
            (border_pad + box_sz + 18, border_pad + int(box_sz * 0.85) + 8),
            cv2.FONT_HERSHEY_SIMPLEX,
            font_scale,
            ink,
            max(2, int(round(font_scale * 2.5))),
            cv2.LINE_AA,
        )
        # Mid-band stripe + barcode + handling icons
        mid_y = int(h_px * 0.48)
        cv2.line(tex, (border_pad + 6, mid_y), (w_px - border_pad - 6, mid_y), ink, 2, cv2.LINE_AA)
        bw = max(50, int(w_px * 0.38))
        bh = max(24, int(h_px * 0.24))
        bx = w_px - border_pad - bw - 12
        by = min(h_px - border_pad - bh - 10, mid_y + 12)
        if bx > border_pad + 8 and by > border_pad + 8:
            _draw_barcode(tex, bx, by, bw, bh, rng)
        # Two upward arrows icon on lower-left
        ax0 = border_pad + 20
        ay1 = h_px - border_pad - 16
        ay0 = max(mid_y + 14, ay1 - max(24, h_px // 4))
        for dx in (0, 22):
            cv2.arrowedLine(
                tex,
                (ax0 + dx, ay1),
                (ax0 + dx, ay0),
                ink,
                2,
                tipLength=0.35,
            )
        cv2.line(tex, (ax0 - 8, ay1 + 5), (ax0 + 30, ay1 + 5), ink, 2)

    # Slight edge darkening simulating cardboard bevel/crease
    edge = max(3, min(h_px, w_px) // 64)
    tex[:edge, :] *= 0.92
    tex[-edge:, :] *= 0.92
    tex[:, :edge] *= 0.92
    tex[:, -edge:] *= 0.92

    tex = cv2.GaussianBlur(tex, (0, 0), sigmaX=1.2)
    return np.clip(tex, 0.08, 0.92).astype(np.float32)


def _make_white_face(rng: np.random.Generator, face_name: str, h_px: int, w_px: int) -> np.ndarray:
    """Create a low-texture matte white cardboard box face with subtle paper grain."""
    base = float(rng.uniform(0.81, 0.87))
    grain = _multi_scale_noise(
        rng,
        h_px,
        w_px,
        scales=((64, 0.014), (20, 0.010), (7, 0.007), (3, 0.005)),
        periodic=False,
    )
    tex = base + grain
    if face_name == "top":
        # Faint folded-lid seam line
        seam_y = h_px // 2
        cv2.line(tex, (0, seam_y), (w_px - 1, seam_y), base - 0.06, 1, cv2.LINE_AA)
    # Very subtle crease near edges
    edge = max(3, min(h_px, w_px) // 64)
    tex[:edge, :] *= 0.96
    tex[-edge:, :] *= 0.96
    tex[:, :edge] *= 0.96
    tex[:, -edge:] *= 0.96
    tex = cv2.GaussianBlur(tex, (0, 0), sigmaX=0.6)
    return np.clip(tex, 0.55, 0.94).astype(np.float32)


def make_box_face_textures(
    rng: np.random.Generator,
    material: str,
    face_sizes_mm: dict[str, tuple[float, float]],
    base_res: int = 384,
) -> dict[str, np.ndarray]:
    """Generate per-face albedo textures for 'print' or 'white' material."""
    if material not in ("print", "white"):
        raise ValueError(f"Unsupported material={material!r}; expected 'print' or 'white'")
    textures: dict[str, np.ndarray] = {}
    for name, (len1, len2) in face_sizes_mm.items():
        # Match texture aspect ratio roughly to physical face aspect ratio
        aspect = float(np.clip(len2 / max(1.0, len1), 0.25, 4.0))
        if aspect >= 1.0:
            w_px = max(96, int(round(base_res / aspect)))
            h_px = base_res
        else:
            w_px = base_res
            h_px = max(96, int(round(base_res * aspect)))
        if material == "print":
            textures[name] = _make_print_face(rng, name, h_px, w_px)
        else:
            textures[name] = _make_white_face(rng, name, h_px, w_px)
    return textures


def make_occluder_textures(rng: np.random.Generator, res: int = 256) -> dict[str, np.ndarray]:
    """Create distinct darker textured surface for the foreground occluder block."""
    textures: dict[str, np.ndarray] = {}
    names = ("bottom", "top", "u_neg", "u_pos", "v_neg", "v_pos")
    for name in names:
        base = float(rng.uniform(0.24, 0.34))
        noise = _multi_scale_noise(
            rng, res, res, scales=((32, 0.045), (12, 0.038), (4, 0.025)), periodic=False
        )
        tex = base + noise
        # Diagonal hazard/ribbed stripes for clear visual separation
        yy, xx = np.mgrid[0:res, 0:res].astype(np.float32)
        stripes = 0.06 * np.sin(2.0 * np.pi * (xx + 0.6 * yy) / 28.0)
        tex = cv2.GaussianBlur(tex + stripes, (0, 0), sigmaX=0.6)
        textures[name] = np.clip(tex, 0.08, 0.65).astype(np.float32)
    return textures
