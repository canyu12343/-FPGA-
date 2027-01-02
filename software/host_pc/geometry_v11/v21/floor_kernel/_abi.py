"""Shared ABI constants, fixed paths, and verification helpers for V21 floor_kernel.

Importing this module has zero side effects (no filesystem writes, no DLL loads,
no subprocesses, no environment searches).
"""
from __future__ import annotations

import hashlib
import os
import struct
import sys
from pathlib import Path

EXPECTED_ABI_VERSION = 1
EXPECTED_POINTER_BITS = 64
MAX_K = 192

DLL_NAME = "floor_kernel_v21.dll"
MANIFEST_NAME = "floor_kernel_v21.manifest.json"
EXPECTED_DLL_RELPATH = ".sim_out/v21/floor_kernel/floor_kernel_v21.dll"

# Expected SIMD / numerical compliance flags bitmask
FLAG_STRICT_IEEE_F32 = 1 << 0
FLAG_NO_FMA = 1 << 1
FLAG_NO_FASTMATH = 1 << 2
REQUIRED_SIMD_FLAGS = FLAG_STRICT_IEEE_F32 | FLAG_NO_FMA | FLAG_NO_FASTMATH

# Size limits for safety
MAX_SOURCE_BYTES = 1 * 1024 * 1024       # 1 MiB
MAX_ARTIFACT_BYTES = 12 * 1024 * 1024    # 12 MiB
MAX_DLL_BYTES = 4 * 1024 * 1024          # 4 MiB
MAX_MANIFEST_BYTES = 64 * 1024           # 64 KiB

SOURCE_FILES = ("floor_kernel.h", "floor_kernel.cpp")

KERNEL_DIR = Path(__file__).resolve().parent
REPO_ROOT = KERNEL_DIR.parents[4]
BUILD_DIR = REPO_ROOT / ".sim_out" / "v21" / "floor_kernel"
DLL_PATH = BUILD_DIR / DLL_NAME
MANIFEST_PATH = BUILD_DIR / MANIFEST_NAME


class FloorKernelError(RuntimeError):
    """Raised when the V21 floor_kernel native artifact cannot be verified or loaded."""


def is_reparse_or_symlink(path: Path) -> bool:
    """Return True if path is a symlink or Windows reparse point (junction, etc.)."""
    if path.is_symlink():
        return True
    if sys.platform == "win32":
        try:
            st = os.lstat(path)
            # FILE_ATTRIBUTE_REPARSE_POINT = 0x0400
            if getattr(st, "st_file_attributes", 0) & 0x0400:
                return True
        except OSError:
            return False
    return False


def verify_no_redirection(path: Path, expected_parent: Path | None = None) -> None:
    """Reject symlinks, junctions, and redirected resolved paths."""
    if is_reparse_or_symlink(path):
        raise FloorKernelError(f"Refusing symlink/reparse path: {path}")
    resolved = path.resolve()
    if resolved != path:
        raise FloorKernelError(f"Refusing redirected path: {path} -> {resolved}")
    if expected_parent is not None and resolved.parent != expected_parent:
        raise FloorKernelError(
            f"Path parent mismatch: {resolved.parent} != {expected_parent}"
        )


def sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def sha256_file(path: Path, max_bytes: int | None = None) -> tuple[str, int, bytes]:
    """Read a regular file once (bounded by max_bytes) and return (hex_sha256, size, data)."""
    if not path.is_file():
        raise FloorKernelError(f"Required file missing: {path}")
    st = os.lstat(path)
    if max_bytes is not None and st.st_size > max_bytes:
        raise FloorKernelError(f"File exceeds size limit ({st.st_size} > {max_bytes}): {path}")
    data = path.read_bytes()
    if max_bytes is not None and len(data) > max_bytes:
        raise FloorKernelError(f"File exceeds size limit ({len(data)} > {max_bytes}): {path}")
    return sha256_bytes(data), len(data), data


def compute_sources_digests(kernel_dir: Path = KERNEL_DIR) -> tuple[dict[str, str], str]:
    """Return (per-file sha256 map, combined deterministic sha256) for C++ sources."""
    per_file: dict[str, str] = {}
    combined = hashlib.sha256()
    for name in SOURCE_FILES:
        src_path = kernel_dir / name
        if is_reparse_or_symlink(src_path):
            raise FloorKernelError(f"Refusing symlinked source file: {src_path}")
        digest, _, _ = sha256_file(src_path, max_bytes=MAX_SOURCE_BYTES)
        per_file[name] = digest
        combined.update(name.encode("utf-8"))
        combined.update(b"\0")
        combined.update(digest.encode("ascii"))
        combined.update(b"\n")
    return per_file, combined.hexdigest()


def verify_pe64_dll_bytes(data: bytes, path: Path) -> None:
    """Validate Windows PE32+ AMD64 DLL headers BEFORE passing bytes to LoadLibrary."""
    if len(data) < 0x100:
        raise FloorKernelError(f"DLL file too small to be valid PE64: {path}")
    if data[0:2] != b"MZ":
        raise FloorKernelError(f"Missing MZ header in DLL: {path}")
    pe_offset = struct.unpack_from("<I", data, 0x3C)[0]
    if pe_offset + 24 + 2 > len(data):
        raise FloorKernelError(f"Invalid PE header offset in DLL: {path}")
    if data[pe_offset : pe_offset + 4] != b"PE\x00\x00":
        raise FloorKernelError(f"Missing PE signature in DLL: {path}")
    machine, _num_sec, _ts, _sym, _nsym, opt_size, characteristics = struct.unpack_from(
        "<HHIIIHH", data, pe_offset + 4
    )
    # IMAGE_FILE_MACHINE_AMD64 = 0x8664
    if machine != 0x8664:
        raise FloorKernelError(
            f"Unexpected PE machine architecture 0x{machine:04x} (expected AMD64 0x8664): {path}"
        )
    # IMAGE_FILE_DLL = 0x2000
    if (characteristics & 0x2000) == 0:
        raise FloorKernelError(f"PE image is not marked as DLL: {path}")
    if opt_size < 2 or pe_offset + 24 + opt_size > len(data):
        raise FloorKernelError(f"Invalid PE optional header size: {path}")
    opt_magic = struct.unpack_from("<H", data, pe_offset + 24)[0]
    # PE32+ (64-bit) magic = 0x020B
    if opt_magic != 0x020B:
        raise FloorKernelError(
            f"Unexpected PE optional header magic 0x{opt_magic:04x} (expected PE32+ 0x020B): {path}"
        )


def is_hex_sha256(value: object) -> bool:
    if not isinstance(value, str) or len(value) != 64:
        return False
    return all(c in "0123456789abcdef" for c in value)
