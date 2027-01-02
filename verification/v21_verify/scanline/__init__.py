"""OmniStereo V21 low-memory single-threaded 5-path scanline stereo Q6 golden model."""
from __future__ import annotations

import numpy as np

from ._loader import load_scanline_dll, verify_build_integrity

INVALID_Q = 0xFFFF

__all__ = ["match", "INVALID_Q", "verify_build_integrity"]

_STATUS_MESSAGES = {
    -1: "Null pointer passed to C++ scanline core",
    -2: "Invalid image dimensions or dmax (require H>0, W>0, 1<=dmax<=255)",
    -3: "Dimension/size arithmetic overflow in C++ scanline core",
    -4: "Memory allocation failure in C++ scanline core",
}


def _validate_image(arr: np.ndarray, name: str) -> np.ndarray:
    if not isinstance(arr, np.ndarray):
        raise TypeError(f"{name} must be a numpy.ndarray, got {type(arr).__name__}")
    if arr.ndim != 2:
        raise ValueError(f"{name} must be 2D (H, W), got shape {arr.shape}")
    if arr.dtype != np.uint8:
        raise ValueError(f"{name} must have dtype uint8, got {arr.dtype}")
    if arr.shape[0] <= 0 or arr.shape[1] <= 0:
        raise ValueError(f"{name} must be non-empty, got shape {arr.shape}")
    if arr.size > 4 * 1024 * 1024 or max(arr.shape) > 16384:
        raise ValueError(f"{name} exceeds the offline memory budget: {arr.shape}")
    return arr if arr.flags["C_CONTIGUOUS"] else np.ascontiguousarray(arr, dtype=np.uint8)


def _validate_mask(mask: np.ndarray | None, expected_shape: tuple[int, int], name: str) -> np.ndarray | None:
    if mask is None:
        return None
    if not isinstance(mask, np.ndarray):
        raise TypeError(f"{name} must be None or numpy.ndarray, got {type(mask).__name__}")
    if mask.ndim != 2 or mask.shape != expected_shape:
        raise ValueError(f"{name} must have shape {expected_shape}, got {mask.shape}")
    if mask.dtype == np.uint8:
        return mask if mask.flags["C_CONTIGUOUS"] else np.ascontiguousarray(mask, dtype=np.uint8)
    if mask.dtype == np.bool_:
        return np.ascontiguousarray(mask, dtype=np.uint8)
    raise ValueError(f"{name} must have dtype uint8 or bool, got {mask.dtype}")


def match(
    left: np.ndarray,
    right: np.ndarray,
    *,
    dmax: int = 96,
    ok_l: np.ndarray | None = None,
    ok_r: np.ndarray | None = None,
) -> dict[str, np.ndarray]:
    """Compute bit-exact V6 Q6 stereo outputs from uint8 stereo pair using O(W*D) scanline buffers.

    Matches verification/sim_python/stereo_v6_golden.run_stereo_v6 with:
      frac=6, strict_mask=True, strict_c63=True, uniq_margin=4, lrc_thresh=1, 5-path SGM, use_zncc=True.
    Does not modify caller inputs.
    """
    if isinstance(dmax, bool) or not isinstance(dmax, (int, np.integer)):
        raise TypeError(f"dmax must be an int, got {type(dmax).__name__}")
    dmax_i = int(dmax)
    if dmax_i < 1 or dmax_i > 255:
        raise ValueError(f"dmax must be in [1, 255], got {dmax_i}")

    l_buf = _validate_image(left, "left")
    r_buf = _validate_image(right, "right")
    if l_buf.shape != r_buf.shape:
        raise ValueError(f"left and right shape mismatch: {l_buf.shape} vs {r_buf.shape}")

    H, W = int(l_buf.shape[0]), int(l_buf.shape[1])

    ol_buf = _validate_mask(ok_l, (H, W), "ok_l")
    or_buf = _validate_mask(ok_r, (H, W), "ok_r")

    lib, _ = load_scanline_dll()

    raw_q = np.empty((H, W), dtype=np.uint16)
    med_q = np.empty((H, W), dtype=np.uint16)
    sgm_conf = np.empty((H, W), dtype=np.uint8)
    ref_q = np.empty((H, W), dtype=np.uint16)
    ref_conf = np.empty((H, W), dtype=np.uint8)
    refined = np.empty((H, W), dtype=np.uint8)
    rect_inv = np.empty((H, W), dtype=np.uint8)

    rc = int(
        lib.v21_scanline_match_v6(
            l_buf.ctypes.data,
            r_buf.ctypes.data,
            0 if ol_buf is None else ol_buf.ctypes.data,
            0 if or_buf is None else or_buf.ctypes.data,
            H,
            W,
            dmax_i,
            raw_q.ctypes.data,
            med_q.ctypes.data,
            sgm_conf.ctypes.data,
            ref_q.ctypes.data,
            ref_conf.ctypes.data,
            refined.ctypes.data,
            rect_inv.ctypes.data,
        )
    )
    if rc != 0:
        msg = _STATUS_MESSAGES.get(rc, f"Unknown scanline C++ error code {rc}")
        if rc == -4:
            raise MemoryError(msg)
        if rc in (-2, -3):
            raise ValueError(msg)
        raise RuntimeError(msg)

    return {
        "raw_q": raw_q,
        "med_q": med_q,
        "sgm_conf": sgm_conf,
        "ref_q": ref_q,
        "ref_conf": ref_conf,
        "refined": refined,
        "rect_inv": rect_inv,
    }
