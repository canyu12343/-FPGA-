"""Strict artifact verification, DLL loading, and score() provider for V21 floor_kernel.

Zero side effects on import: nothing is loaded, allocated, or checked until
prepare() is explicitly called.
"""
from __future__ import annotations

import ctypes
import json
import struct
import sys
import threading
from pathlib import Path
from typing import Callable

import numpy as np

from ._abi import (
    BUILD_DIR,
    DLL_NAME,
    EXPECTED_ABI_VERSION,
    EXPECTED_DLL_RELPATH,
    EXPECTED_POINTER_BITS,
    FloorKernelError,
    KERNEL_DIR,
    MANIFEST_NAME,
    MAX_DLL_BYTES,
    MAX_K,
    MAX_MANIFEST_BYTES,
    REQUIRED_SIMD_FLAGS,
    compute_sources_digests,
    is_hex_sha256,
    sha256_file,
    verify_no_redirection,
    verify_pe64_dll_bytes,
)

# Restrict Windows DLL dependency resolution strictly to System32 (never PATH/CWD/TEMP).
_LOAD_LIBRARY_SEARCH_SYSTEM32 = 0x00001000

# Thread-local reusable tile buffer cap: 16M float32 = 64 MiB (HD 6420x192 is 4.93 MiB).
_MAX_CACHED_TILE_FLOATS = 16 * 1024 * 1024

# Native little-endian dtype check (x86_64)
_NATIVE_F32 = np.dtype("<f4")
_NATIVE_F64 = np.dtype("<f8")

_HANDLE_LOCK = threading.Lock()
_LOADED_HANDLES: dict[tuple[str, str], ctypes.WinDLL] = {}


def _free_library(dll: ctypes.WinDLL) -> None:
    handle = getattr(dll, "_handle", None)
    if handle:
        kernel32 = ctypes.WinDLL("kernel32", use_last_error=True)
        kernel32.FreeLibrary.argtypes = [ctypes.c_void_p]
        kernel32.FreeLibrary.restype = ctypes.c_int
        kernel32.FreeLibrary(ctypes.c_void_p(handle))


def _check_host_platform() -> None:
    if sys.platform != "win32":
        raise FloorKernelError(f"Unsupported platform {sys.platform!r}; expected 'win32'")
    ptr_bits = struct.calcsize("P") * 8
    if ptr_bits != EXPECTED_POINTER_BITS:
        raise FloorKernelError(
            f"Unsupported Python pointer width {ptr_bits}-bit; expected {EXPECTED_POINTER_BITS}-bit"
        )
    if sys.byteorder != "little":
        raise FloorKernelError(f"Unsupported host byteorder {sys.byteorder!r}; expected 'little'")


def _verify_manifest_and_dll(
    build_dir: Path,
    kernel_dir: Path,
    *,
    expected_relpath: str = EXPECTED_DLL_RELPATH,
) -> tuple[Path, str]:
    """Validate fixed paths, manifest metadata, source digests, PE64 headers, and DLL SHA-256."""
    _check_host_platform()

    if not build_dir.is_dir():
        raise FloorKernelError(f"Missing floor_kernel build directory: {build_dir}")
    verify_no_redirection(build_dir)

    manifest_path = build_dir / MANIFEST_NAME
    dll_path = build_dir / DLL_NAME

    if not manifest_path.is_file():
        raise FloorKernelError(
            f"Missing floor_kernel manifest: {manifest_path} (run verification/v21_verify/floor_kernel/build.py)"
        )
    if not dll_path.is_file():
        raise FloorKernelError(
            f"Missing floor_kernel DLL: {dll_path} (run verification/v21_verify/floor_kernel/build.py)"
        )

    verify_no_redirection(manifest_path, expected_parent=build_dir)
    verify_no_redirection(dll_path, expected_parent=build_dir)

    _, _, manifest_bytes = sha256_file(manifest_path, max_bytes=MAX_MANIFEST_BYTES)
    try:
        manifest = json.loads(manifest_bytes.decode("utf-8"))
    except (UnicodeDecodeError, json.JSONDecodeError) as exc:
        raise FloorKernelError(f"Corrupted manifest JSON at {manifest_path}: {exc}") from exc

    if not isinstance(manifest, dict):
        raise FloorKernelError(f"Manifest must be a JSON object: {manifest_path}")

    abi_ver = manifest.get("abi_version")
    if type(abi_ver) is not int or abi_ver != EXPECTED_ABI_VERSION:
        raise FloorKernelError(
            f"Manifest abi_version mismatch: got {abi_ver!r}, expected {EXPECTED_ABI_VERSION}"
        )

    ptr_bits = manifest.get("pointer_bits")
    if type(ptr_bits) is not int or ptr_bits != EXPECTED_POINTER_BITS:
        raise FloorKernelError(
            f"Manifest pointer_bits mismatch: got {ptr_bits!r}, expected {EXPECTED_POINTER_BITS}"
        )

    if manifest.get("dll_name") != DLL_NAME:
        raise FloorKernelError(
            f"Manifest dll_name mismatch: got {manifest.get('dll_name')!r}, expected {DLL_NAME!r}"
        )

    if manifest.get("dll_relpath") != expected_relpath:
        raise FloorKernelError(
            f"Manifest dll_relpath mismatch: got {manifest.get('dll_relpath')!r}, expected {expected_relpath!r}"
        )

    expected_dll_sha = manifest.get("dll_sha256")
    if not is_hex_sha256(expected_dll_sha):
        raise FloorKernelError(f"Invalid manifest dll_sha256: {expected_dll_sha!r}")

    expected_dll_size = manifest.get("dll_size")
    if type(expected_dll_size) is not int or expected_dll_size <= 0 or expected_dll_size > MAX_DLL_BYTES:
        raise FloorKernelError(f"Invalid manifest dll_size: {expected_dll_size!r}")

    # Verify source digests match current C++ sources on disk (reject stale DLL).
    src_per_file, src_combined = compute_sources_digests(kernel_dir)
    if manifest.get("sources") != src_per_file or manifest.get("sources_digest") != src_combined:
        raise FloorKernelError(
            "floor_kernel DLL is out of date with C++ sources (sources_digest mismatch); rebuild required"
        )

    # Read DLL once, validate size, PE32+ AMD64 DLL headers, and SHA-256 BEFORE LoadLibrary.
    actual_sha, actual_size, dll_bytes = sha256_file(dll_path, max_bytes=MAX_DLL_BYTES)
    if actual_size != expected_dll_size:
        raise FloorKernelError(
            f"DLL size mismatch: disk={actual_size} bytes, manifest={expected_dll_size} bytes"
        )
    verify_pe64_dll_bytes(dll_bytes, dll_path)
    if actual_sha != expected_dll_sha:
        raise FloorKernelError(
            f"DLL SHA-256 mismatch: disk={actual_sha}, manifest={expected_dll_sha}"
        )

    # Re-check redirection immediately prior to loading.
    verify_no_redirection(dll_path, expected_parent=build_dir)
    return dll_path, actual_sha


def _bind_and_verify_abi(dll: ctypes.WinDLL, dll_path: Path) -> None:
    """Bind ctypes signatures and verify runtime ABI / pointer-width / SIMD flags."""
    try:
        fn_abi = dll.floor_kernel_abi_version
        fn_bits = dll.floor_kernel_pointer_bits
        fn_simd = dll.floor_kernel_simd_flags
        fn_val = dll.floor_kernel_validate_inputs_f32_f64
        fn_fuse = dll.floor_kernel_fuse_tile_f32
    except AttributeError as exc:
        raise FloorKernelError(f"Missing required exported symbol in {dll_path}: {exc}") from exc

    fn_abi.argtypes = []
    fn_abi.restype = ctypes.c_uint32

    fn_bits.argtypes = []
    fn_bits.restype = ctypes.c_uint32

    fn_simd.argtypes = []
    fn_simd.restype = ctypes.c_uint32

    fn_val.argtypes = [
        ctypes.c_void_p,
        ctypes.c_void_p,
        ctypes.c_void_p,
        ctypes.c_void_p,
        ctypes.c_void_p,
        ctypes.c_size_t,
        ctypes.c_size_t,
    ]
    fn_val.restype = ctypes.c_int32

    fn_fuse.argtypes = [
        ctypes.c_void_p,
        ctypes.c_void_p,
        ctypes.c_void_p,
        ctypes.c_size_t,
        ctypes.c_size_t,
    ]
    fn_fuse.restype = ctypes.c_int32

    got_abi = int(fn_abi())
    if got_abi != EXPECTED_ABI_VERSION:
        raise FloorKernelError(
            f"DLL ABI version mismatch: got {got_abi}, expected {EXPECTED_ABI_VERSION}"
        )

    got_bits = int(fn_bits())
    if got_bits != EXPECTED_POINTER_BITS:
        raise FloorKernelError(
            f"DLL pointer width mismatch: got {got_bits}-bit, expected {EXPECTED_POINTER_BITS}-bit"
        )

    got_flags = int(fn_simd())
    if (got_flags & REQUIRED_SIMD_FLAGS) != REQUIRED_SIMD_FLAGS:
        raise FloorKernelError(
            f"DLL missing required strict IEEE-754 flags: got 0x{got_flags:x}, need 0x{REQUIRED_SIMD_FLAGS:x}"
        )


def _load_verified_dll(
    build_dir: Path,
    kernel_dir: Path,
    *,
    expected_relpath: str = EXPECTED_DLL_RELPATH,
) -> tuple[ctypes.WinDLL, Path, str]:
    dll_path, dll_sha = _verify_manifest_and_dll(
        build_dir, kernel_dir, expected_relpath=expected_relpath
    )
    cache_key = (str(dll_path), dll_sha)
    with _HANDLE_LOCK:
        cached = _LOADED_HANDLES.get(cache_key)
        if cached is not None:
            return cached, dll_path, dll_sha

        try:
            dll = ctypes.WinDLL(str(dll_path), winmode=_LOAD_LIBRARY_SEARCH_SYSTEM32)
        except OSError as exc:
            raise FloorKernelError(f"Failed to load verified DLL {dll_path}: {exc}") from exc

        try:
            _bind_and_verify_abi(dll, dll_path)
        except Exception:
            _free_library(dll)
            raise

        _LOADED_HANDLES[cache_key] = dll
        return dll, dll_path, dll_sha


class _BoundScore:
    """Bound callable returned by prepare(); safe as standalone function or class attribute."""

    __slots__ = ("_fn", "dll_path", "dll_sha256", "abi_version", "simd_flags")

    def __init__(self, fn: Callable, dll_path: Path, dll_sha: str, simd_flags: int) -> None:
        self._fn = fn
        self.dll_path = str(dll_path)
        self.dll_sha256 = dll_sha
        self.abi_version = EXPECTED_ABI_VERSION
        self.simd_flags = simd_flags

    def __call__(
        self,
        r: np.ndarray,
        pv: np.ndarray,
        cols: np.ndarray,
        errs: np.ndarray,
        wt: np.ndarray,
    ) -> np.ndarray:
        return self._fn(r, pv, cols, errs, wt)


def _build_score_callable(dll: ctypes.WinDLL, dll_path: Path, dll_sha: str) -> Callable:
    fn_val = dll.floor_kernel_validate_inputs_f32_f64
    fn_fuse = dll.floor_kernel_fuse_tile_f32
    tls = threading.local()

    def _get_tile_buffer(n_rows: int, k_cols: int) -> tuple[np.ndarray, int]:
        need = n_rows * k_cols
        if need > _MAX_CACHED_TILE_FLOATS:
            arr = np.empty((n_rows, k_cols), dtype=np.float32)
            return arr, arr.__array_interface__["data"][0]
        buf = getattr(tls, "buf", None)
        if buf is None or buf.size < need:
            # Round up to full 192-column stride for n_rows so varying K reuses the same buffer.
            alloc = min(_MAX_CACHED_TILE_FLOATS, max(need, n_rows * MAX_K))
            buf = np.empty(alloc, dtype=np.float32)
            tls.buf = buf
            tls.buf_ptr = buf.__array_interface__["data"][0]
        return buf[:need].reshape(n_rows, k_cols), tls.buf_ptr

    def score(r: np.ndarray, pv: np.ndarray, cols: np.ndarray, errs: np.ndarray, wt: np.ndarray) -> np.ndarray:
        """Exact float32-equivalent accelerated score matching v19/support_cold_fast.score."""
        if any(type(a) is not np.ndarray for a in (r, pv, cols, errs, wt)):
            raise TypeError("r, pv, cols, errs, wt must all be numpy.ndarray instances")

        if (
            r.dtype != _NATIVE_F32
            or cols.dtype != _NATIVE_F32
            or errs.dtype != _NATIVE_F32
            or wt.dtype != _NATIVE_F32
            or pv.dtype != _NATIVE_F64
        ):
            raise TypeError(
                "Expected native little-endian dtypes: r/cols/errs/wt=float32, pv=float64"
            )

        if r.ndim != 2 or r.shape[1] != 3:
            raise ValueError(f"Expected r shape (N, 3), got {r.shape}")
        if pv.ndim != 2 or pv.shape[1] != 3:
            raise ValueError(f"Expected pv shape (K, 3), got {pv.shape}")

        n_rows = int(r.shape[0])
        k_cols = int(pv.shape[0])
        if n_rows < 1:
            raise ValueError(f"Expected N >= 1, got N={n_rows}")
        if k_cols < 1 or k_cols > MAX_K:
            raise ValueError(f"Expected 1 <= K <= {MAX_K}, got K={k_cols}")

        if cols.shape != (n_rows, 1):
            raise ValueError(f"Expected cols shape ({n_rows}, 1), got {cols.shape}")
        if errs.shape != (n_rows, 1):
            raise ValueError(f"Expected errs shape ({n_rows}, 1), got {errs.shape}")
        if wt.shape != (n_rows,):
            raise ValueError(f"Expected wt shape ({n_rows},), got {wt.shape}")

        # A byte-offset view can be contiguous but misaligned for scalar C++.
        # The original striding of the two BLAS calls must be preserved.
        r_c, pv_c, cols_c, errs_c, wt_c = (
            a if a.flags.c_contiguous and a.flags.aligned else np.require(a, requirements=['C','A'])
            for a in (r, pv, cols, errs, wt)
        )

        r_ptr = r_c.__array_interface__["data"][0]
        pv_ptr = pv_c.__array_interface__["data"][0]
        cols_ptr = cols_c.__array_interface__["data"][0]
        errs_ptr = errs_c.__array_interface__["data"][0]
        wt_ptr = wt_c.__array_interface__["data"][0]

        rc_val = int(
            fn_val(
                r_ptr,
                pv_ptr,
                cols_ptr,
                errs_ptr,
                wt_ptr,
                n_rows,
                k_cols,
            )
        )
        if rc_val != 0:
            if rc_val == -5:
                raise ValueError("Non-finite (NaN/Inf) value detected in r, pv, cols, or wt")
            if rc_val == -6:
                raise ValueError("errs must be finite and strictly positive (> 0)")
            raise ValueError(f"floor_kernel input validation failed with code {rc_val}")

        # Preserve exact BLAS SGEMM layout & order: r @ pv.T.astype("f")
        pv_f = pv.T.astype(np.float32)
        tile, tile_ptr = _get_tile_buffer(n_rows, k_cols)
        np.matmul(r, pv_f, out=tile)

        rc_fuse = int(
            fn_fuse(
                tile_ptr,
                cols_ptr,
                errs_ptr,
                n_rows,
                k_cols,
            )
        )
        if rc_fuse != 0:
            raise RuntimeError(f"floor_kernel_fuse_tile_f32 failed with code {rc_fuse}")

        # Preserve exact BLAS SGEMV reduction order: tile.T @ wt
        return tile.T @ wt

    score.__name__ = "score"
    return _BoundScore(score, dll_path, dll_sha, int(dll.floor_kernel_simd_flags()))


def _prepare_at(
    build_dir: Path,
    kernel_dir: Path,
    *,
    expected_relpath: str = EXPECTED_DLL_RELPATH,
) -> Callable:
    """Internal helper for isolated negative tests only; never exported publicly."""
    dll, dll_path, dll_sha = _load_verified_dll(
        build_dir, kernel_dir, expected_relpath=expected_relpath
    )
    return _build_score_callable(dll, dll_path, dll_sha)


def prepare() -> Callable:
    """Verify and load the fixed V21 floor_kernel DLL and return bound score()."""
    dll, dll_path, dll_sha = _load_verified_dll(
        BUILD_DIR, KERNEL_DIR, expected_relpath=EXPECTED_DLL_RELPATH
    )
    return _build_score_callable(dll, dll_path, dll_sha)
