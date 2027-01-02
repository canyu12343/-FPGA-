"""Controlled, integrity-verified DLL loader for V21 scanline (runtime only, never compiles)."""
from __future__ import annotations

import ctypes
import json
from pathlib import Path
from typing import Any

from ._paths import (
    BUILD_DIR,
    DLL_NAME,
    DLL_PATH,
    EXPECTED_ABI_VERSION,
    MANIFEST_PATH,
    compute_sources_digests,
    sha256_file,
)

# LoadLibraryExW flag: resolve DLL dependencies strictly from System32 (no CWD/PATH search).
_LOAD_LIBRARY_SEARCH_SYSTEM32 = 0x00000800

_CACHED_LIB: Any = None
_CACHED_MANIFEST: dict[str, Any] | None = None


def _assert_inside_build_dir(path: Path) -> Path:
    build_real = BUILD_DIR.resolve(strict=True)
    target_real = path.resolve(strict=True)
    if build_real != BUILD_DIR or target_real.parent != build_real:
        raise RuntimeError(f"Refusing to load file outside fixed build directory: {target_real}")
    if path.is_symlink():
        raise RuntimeError(f"Refusing to load symlinked build artifact: {path}")
    return target_real


def verify_build_integrity() -> dict[str, Any]:
    """Verify manifest, live C++ source SHA-256 digests, and local DLL SHA-256 digest."""
    if not MANIFEST_PATH.is_file() or not DLL_PATH.is_file():
        raise RuntimeError(
            "V21 scanline DLL is not built yet. Run:\n"
            "  python -B -X utf8 verification/v21_verify/scanline/build.py"
        )

    manifest_real = _assert_inside_build_dir(MANIFEST_PATH)
    dll_real = _assert_inside_build_dir(DLL_PATH)

    try:
        manifest = json.loads(manifest_real.read_text(encoding="utf-8"))
    except Exception as exc:
        raise RuntimeError(f"Invalid scanline manifest JSON: {manifest_real}") from exc

    if manifest.get("dll_name") != DLL_NAME:
        raise RuntimeError("Manifest dll_name mismatch; rebuild required.")

    live_per_file, live_combined = compute_sources_digests()
    if manifest.get("sources") != live_per_file or manifest.get("sources_digest") != live_combined:
        raise RuntimeError(
            "C++ source digest does not match built DLL manifest. Rebuild with:\n"
            "  python -B -X utf8 verification/v21_verify/scanline/build.py"
        )

    live_dll_sha = sha256_file(dll_real)
    if manifest.get("dll_sha256") != live_dll_sha:
        raise RuntimeError(
            "Local DLL SHA-256 digest does not match manifest; refusing to load. Rebuild with:\n"
            "  python -B -X utf8 verification/v21_verify/scanline/build.py"
        )

    if int(manifest.get("abi_version", -1)) != EXPECTED_ABI_VERSION:
        raise RuntimeError("Manifest ABI version mismatch; rebuild required.")

    return manifest


def load_scanline_dll() -> tuple[ctypes.CDLL, dict[str, Any]]:
    """Verify source + DLL digests and load the local DLL with restricted search flags."""
    global _CACHED_LIB, _CACHED_MANIFEST
    manifest = verify_build_integrity()
    if _CACHED_LIB is not None and _CACHED_MANIFEST is not None:
        if _CACHED_MANIFEST.get("dll_sha256") == manifest.get("dll_sha256"):
            return _CACHED_LIB, _CACHED_MANIFEST

    dll_real = _assert_inside_build_dir(DLL_PATH)
    lib = ctypes.CDLL(str(dll_real), winmode=_LOAD_LIBRARY_SEARCH_SYSTEM32)

    lib.v21_scanline_abi_version.argtypes = []
    lib.v21_scanline_abi_version.restype = ctypes.c_uint32
    abi = int(lib.v21_scanline_abi_version())
    if abi != EXPECTED_ABI_VERSION:
        raise RuntimeError(f"DLL ABI mismatch: got 0x{abi:08x}, expected 0x{EXPECTED_ABI_VERSION:08x}")

    u8_p = ctypes.c_void_p
    u16_p = ctypes.c_void_p
    lib.v21_scanline_match_v6.argtypes = [
        u8_p,          # left
        u8_p,          # right
        u8_p,          # ok_l (nullable)
        u8_p,          # ok_r (nullable)
        ctypes.c_int32,  # height
        ctypes.c_int32,  # width
        ctypes.c_int32,  # dmax
        u16_p,         # raw_q
        u16_p,         # med_q
        u8_p,          # sgm_conf
        u16_p,         # ref_q
        u8_p,          # ref_conf
        u8_p,          # refined
        u8_p,          # rect_inv
    ]
    lib.v21_scanline_match_v6.restype = ctypes.c_int32

    _CACHED_LIB = lib
    _CACHED_MANIFEST = manifest
    return lib, manifest
